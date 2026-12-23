### Fase 1: Bitrate (encontrar o teto sem *bufferbloat*)

Comece com a latência SRT folgada (`800 ms`) para isolar o limite real da banda de upload no Wi-Fi + Starlink.

**Fixos:** `720p` · `30 fps` · `GOP 1s` · `SRT Latency 800 ms`

| Ordem | Bitrate (Mbps) | Nome sugerido (`--nome`) | Papel na rodada |
| --- | --- | --- | --- |
| 1 | **2.0** | `wifi_720p_30fps_2.0mbps_lat800_gop1` | Baseline seguro |
| 2 | **4.0** | `wifi_720p_30fps_4.0mbps_lat800_gop1` | Candidato principal |
| 3 | **5.0** | `wifi_720p_30fps_5.0mbps_lat800_gop1` | Limite confortável para 8,86 Mbps |
| 4 | **6.0** | `wifi_720p_30fps_6.0mbps_lat800_gop1` | Teste de estresse (teto prático) |
| 5 | **3.0** | `wifi_720p_30fps_3.0mbps_lat800_gop1` | Ajuste fino (se 4 Mbps degradar) |
| 6 | **1.5** | `wifi_720p_30fps_1.5mbps_lat800_gop1` | Perfil de contingência |
| 7 | **1.0** | `wifi_720p_30fps_1.0mbps_lat800_gop1` | Perfil mínimo de emergência |

**Escolha de B*:** Pegue o maior bitrate em que `rtt_p95_ms` não suba bruscamente em relação ao baseline (`2.0 Mbps`) e `seg_com_descarte_pct` fique próximo de zero.

---

### Fase 2: SRT Latency (ordem não sequencial)

Com o bitrate estável (**B***), varra a latência de forma intercalada para evitar que uma oscilação momentânea da Starlink ou do Wi-Fi prejudique apenas os valores de uma ponta.

**Fixos:** `720p` · `30 fps` · `Bitrate B*` · `GOP 1s`

| Ordem | SRT Latency (ms) | Nome sugerido (`--nome`) | Faixa testada |
| --- | --- | --- | --- |
| 1 | **500** | `wifi_720p_30fps_B_lat500_gop1` | Médio (referência) |
| 2 | **120** | `wifi_720p_30fps_B_lat120_gop1` | Baixo (abaixo do RTT do controle) |
| 3 | **1200** | `wifi_720p_30fps_B_lat1200_gop1` | Alto (folga para *handoffs*) |
| 4 | **300** | `wifi_720p_30fps_B_lat300_gop1` | Médio-baixo (limite útil provável) |
| 5 | **2000** | `wifi_720p_30fps_B_lat2000_gop1` | Extremo alto (teto de estabilidade) |
| 6 | **50** | `wifi_720p_30fps_B_lat50_gop1` | Extremo baixo (teste de falha) |
| 7 | **800** | `wifi_720p_30fps_B_lat800_gop1` | Médio-alto |
| 8 | **200** | `wifi_720p_30fps_B_lat200_gop1` | Baixo (no limite do RTT base) |

**Escolha de L*:** Pegue a menor latência em que `congelamentos = 0` e `pior_minuto_pct` continue aceitável para pilotagem.

---

### Fase 3: Keyframe Interval (GOP)

Com a banda (**B***) e o buffer (**L***) calibrados, avalie se *I-frames* mais frequentes aumentam retransmissões ou se ajudam na recuperação.

**Fixos:** `720p` · `30 fps` · `Bitrate B*` · `SRT Latency L*`

| Ordem | Keyframe (s) | Nome sugerido (`--nome`) | O que comparar no CSV |
| --- | --- | --- | --- |
| 1 | **1** | `wifi_720p_30fps_B_latL_gop1` | Recuperação rápida vs. picos de banda |
| 2 | **3** | `wifi_720p_30fps_B_latL_gop3` | Banda mais suave vs. congelamento mais longo |
| 3 | **2** | `wifi_720p_30fps_B_latL_gop2` | Meio-termo |

**Escolha de G*:** Fique com `1s` se não piorar `seg_com_retrans_pct` e `pkt_drop`; caso piore, fixe em `2s`.

---

### Fase 4: Resolução e FPS

Por fim, teste os perfis visuais mantendo o transporte otimizado (**B***, **L***, **G***) para mapear os degraus do seu futuro algoritmo adaptativo.

**Fixos:** `Bitrate B*` · `SRT Latency L*` · `Keyframe G*`

| Ordem | Resolução | FPS | Nome sugerido (`--nome`) | Perfil no algoritmo |
| --- | --- | --- | --- | --- |
| 1 | **720p** | **30** | `wifi_720p_30fps_B_latL_gopG` | Padrão de pilotagem |
| 2 | **1080p** | **30** | `wifi_1080p_30fps_B_latL_gopG` | Alta definição (se B* suportar sem borrar) |
| 3 | **720p** | **25** | `wifi_720p_25fps_B_latL_gopG` | Redução leve de carga |
| 4 | **720p** | **20** | `wifi_720p_20fps_B_latL_gopG` | Redução moderada |
| 5 | **720p** | **15** | `wifi_720p_15fps_B_latL_gopG` | Limite mínimo para voo fluido |
| 6 | **480p** | **30** | `wifi_480p_30fps_B_latL_gopG` | Contingência com boa fluidez |
| 7 | **480p** | **15** | `wifi_480p_15fps_B_latL_gopG` | Emergência (banda degradada) |
| 8 | **480p** | **10** | `wifi_480p_10fps_B_latL_gopG` | Link severamente degradado |
| 9 | **480p** | **5** | `wifi_480p_5fps_B_latL_gopG` | Último recurso (retorno/inspeção) |