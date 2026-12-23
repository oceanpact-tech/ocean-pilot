/**
 ******************************************************************************
 * @file    manual_control_handler.cpp
 * @brief   Implementation of DJI Virtual Stick lifecycle and joystick handling.
 *
 * This file implements the ManualControlHandler class. It manages the 
 * periodic synchronization of the DJI Virtual Stick state (including pilot 
 * manual override detection and 1.5s enable retries) and processes incoming 
 * MAVLink MANUAL_CONTROL messages at 20 Hz.
 *
 * @author  Thiago Marques de Oliveira
 * @date    October, 2026
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/

#include "mavlink_bridge/manual_control_handler.hpp"

#include <iostream>
#include <string>

// Composed modules
#include "mavlink_bridge/flight_state_manager.hpp"
#include "mavlink_bridge/flight_primitives.hpp"
#include "mavlink_bridge/flight_action_executor.hpp"
#include "mavlink_bridge/mission_handler.hpp"
#include "mavlink_bridge/mission_executor.hpp"
#include "mavlink_bridge/ground_station_logger.hpp"
#include "mavlink_bridge/telemetry_publisher.hpp"
#include "mavlink_bridge/maneuver_runner.hpp"

// Helpers
#include "mavlink_bridge/utils/mavlink_json_utils.hpp"


/* Public Class Methods ------------------------------------------------------*/

ManualControlHandler::ManualControlHandler(
    // DJI API
    DJIInterface& dji,
    // Composed modules
    FlightStateManager& state_manager,
    FlightActionExecutor& flight_action_executor,
    FlightPrimitives& flight_primitives,
    MissionHandler& mission_handler,
    MissionExecutor& mission_executor,
    GroundStationLogger& ground_station_logger,
    TelemetryPublisher& telemetry_publisher,
    ManeuverRunner& maneuver_runner
)
    : // DJI API
      dji_(dji),
      // Composed modules
      state_manager_(state_manager),
      flight_primitives_(flight_primitives),
      flight_action_executor_(flight_action_executor),
      mission_handler_(mission_handler),
      mission_executor_(mission_executor),
      ground_station_logger_(ground_station_logger),
      telemetry_publisher_(telemetry_publisher),
      maneuver_runner_(maneuver_runner),
      // General attributes
      last_enable_attempt_(std::chrono::steady_clock::now() - std::chrono::seconds(5)),
      last_stick_send_(std::chrono::steady_clock::now())
{
}

void ManualControlHandler::maintain_virtual_stick()
{
    const bool is_virtual_stick_enabled = this->dji_.is_virtual_stick_enabled();
    const bool is_armed                 = this->dji_.is_armed();

    // If pilot takes control back via manual override, drop Posctl and revert to Hold.
    // A running maneuver notices the override by itself and unwinds.
    if (this->dji_.is_manual_override_active())
    {
        this->state_manager_.on_manual_override_active();
        if (is_virtual_stick_enabled)
            this->dji_.disable_virtual_stick();
        return;
    }

    // Disable Virtual Stick if not wanted by current state or drone is disarmed.
    if (!this->state_manager_.should_virtual_stick_be_enabled(is_armed))
    {
        if (is_virtual_stick_enabled)
            this->dji_.disable_virtual_stick();
        return;
    }

    // Retry enabling Virtual Stick every 1.5 seconds if required but not yet active.
    if (!is_virtual_stick_enabled)
    {
        auto now = std::chrono::steady_clock::now();

        if (!this->is_virtual_stick_enabling_ && 
            std::chrono::duration_cast<std::chrono::milliseconds>(now - this->last_enable_attempt_).count() >= 1500)
        {
            this->is_virtual_stick_enabling_ = true;
            this->last_enable_attempt_       = now;

            this->dji_.enable_virtual_stick([this](bool success) {
                this->is_virtual_stick_enabling_ = false;
                if (!success) {
                    std::cerr << "[ManualControlHandler] Falha HTTP ao enviar enableVirtualStick\n";
                }
            });
        }
    }
}

bool ManualControlHandler::handle_manual_control_message(const mavsdk::Mavsdk::MavlinkMessage& msg)
{
    if (!this->dji_.is_virtual_stick_enabled())
    {
        this->log_stick_outcome(
            this->dji_.is_manual_override_active()
                ? "DESCARTADA: Virtual Stick desligado (manual override ativo no RC DJI)"
                : "DESCARTADA: Virtual Stick desligado (modo atual nao e Position, drone desarmado ou VS ainda ativando)",
            false);
        return true;
    }

    // Joystick frames (even neutral ones) must not cancel the commands of a running maneuver.
    if (!this->state_manager_.is_manual_input_allowed())
    {
        this->log_stick_outcome("DESCARTADA: manobra em andamento (takeoff/land/RTL/missao/reposition)", false);
        return true;
    }

    auto lx_str = extract_json_value(msg.fields_json, "r"); // Yaw      (-1000 to 1000)
    auto ly_str = extract_json_value(msg.fields_json, "z"); // Throttle (0 to 1000)
    auto rx_str = extract_json_value(msg.fields_json, "y"); // Roll     (-1000 to 1000)
    auto ry_str = extract_json_value(msg.fields_json, "x"); // Pitch    (-1000 to 1000)

    if (rx_str && ry_str && lx_str && ly_str)
    {
        float lx = std::stof(lx_str.value());
        float ly = std::stof(ly_str.value());
        float rx = std::stof(rx_str.value());
        float ry = std::stof(ry_str.value());

        float div = this->stick_scale_divider_.load();
        if (div < 0.1f)
            div = 1.0f;

        lx = (lx / 1000.f) / div;
        ly = ((ly - 500.f) / 500.f) / div;
        rx = (rx / 1000.f) / div;
        ry = (ry / 1000.f) / div;

        std::string payload = std::to_string(lx) + "," +
                              std::to_string(ly) + "," +
                              std::to_string(rx) + "," +
                              std::to_string(ry);

        auto now = std::chrono::steady_clock::now();

        // Send at 20 Hz (every 50ms)
        bool sent = false;
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - this->last_stick_send_).count() >= 50)
        {
            this->dji_.send_stick(payload);
            this->last_stick_send_ = now;
            sent = true;
        }

        this->log_stick_outcome("REPASSADA ao Virtual Stick (VS ativo, sem manual override)", sent);
        return true;
    }

    this->log_stick_outcome("DESCARTADA: mensagem sem os campos x/y/z/r", false);
    return false;
}

void ManualControlHandler::log_stick_outcome(const std::string& status, bool forwarded)
{
    const auto now = std::chrono::steady_clock::now();

    if (status != this->stick_log_status_)
    {
        std::cout << "[MANUAL_CONTROL] " << status << '\n';
        this->stick_log_status_    = status;
        this->stick_log_since_     = now;
        this->stick_log_received_  = 0;
        this->stick_log_forwarded_ = 0;
    }

    this->stick_log_received_++;
    if (forwarded)
        this->stick_log_forwarded_++;

    if (now - this->stick_log_since_ >= std::chrono::seconds(1))
    {
        std::cout << "[MANUAL_CONTROL] ultimo 1 s: " << this->stick_log_received_ << " recebidas, "
                  << this->stick_log_forwarded_ << " enviadas ao drone | " << status << '\n';
        this->stick_log_since_     = now;
        this->stick_log_received_  = 0;
        this->stick_log_forwarded_ = 0;
    }
}

void ManualControlHandler::set_stick_scale_divider(float divider) noexcept
{
    if (divider >= 0.1f)
        this->stick_scale_divider_.store(divider);
}