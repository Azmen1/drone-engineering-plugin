> **Status:** Historical upgrade roadmap (`v1.3.6 → v2.0.0`, completed and superseded by **`v2.1.0`**). Preserved in Portuguese at its original path and section numbering for parameter provenance citations in `skills/*/scripts/*.py`.

# Roadmap de Melhorias — `drone-engineering` (`v1.3.6` → `v2.0.0`)

> **Base de planejamento:** [analise-referencias.md](analise-referencias.md) (39/39 arquivos auditados em `drone-engineering/`) + inspeção do repositório atual (`v1.3.6`).  
> **Escopo principal:** estritamente os **6 módulos já definidos no contexto (A–F)**, decompostos em **7 fases pequenas, independentes e ordenadas por dependência e risco**.  
> **Nota:** melhorias extras reveladas pelos artigos foram isoladas na Seção 3 (*Sugestões opcionais — fora do escopo atual*).

---

## 1. Visão Geral, Restrições Arquiteturais e Grafo de Dependências

### 1.1 Restrições Herdadas do Repositório (`v1.3.6`)
1. **Python 3 *stdlib* puro:** nenhuma dependência externa (`numpy`, `scipy`, `pyulog`, `pymavlink`, `kiutils` proibidos no runtime).
2. **Segurança numérica e CLI determinística:** rejeitar `NaN`/`Inf` (CLI e JSON), sair com código `2` e `Error:` em falhas de entrada, e serializar JSON com `allow_nan=False`.
3. **Verificação contínua:** toda fase deve preservar `python3 -B scripts/verify_plugin.py --skip-cli` (executado em CI Python 3.12) e `agy plugin validate --strict .`.
4. **Compatibilidade multiplataforma:** evitar scripts `.sh` em hooks (preferir `python3`, conforme ressalva `cmd.exe` em `antigravity-hooks-official.md`).

### 1.2 Ordem de Fases (Dependência × Risco)

```text
Fase 1 (F-Parte 1: Hooks PreToolUse nativo)    [Risco: baixo | Rede de segurança antes de gerar .parm]
   │
   ▼
Fase 2 (Módulo A: uav_export.py SDF/URDF/.parm)[Risco: médio-baixo | Reusa uav_physics_sim + frame_transform]
   │
   ├──► Fase 3 (F-Parte 2: battery_opt.py S×P)  [Risco: baixo | Híbrido: DCIR fixo + gray-box opcional]
   ├──► Fase 4 (Módulo B: fixed-wing-vtol)      [Risco: médio | Asa Fixa + QuadPlane v1]
   ├──► Fase 5 (Módulo C: rf-link-budget)       [Risco: baixo | Independente]
   ├──► Fase 6a (Módulo D: CSV + FFT + pack_ir) [Risco: médio | Motor analítico stdlib puro]
   │       └──► Fase 6b (Módulo D: .ulg + .bin) [Risco: alto  | Decoders binários no mesmo motor]
   └──► Fase 7 (Módulo E: kicad_audit.py)       [Risco: alto  | Parser S-expr + regras AN4488 escopadas]
```

*Justificativa:* a **Fase 1** blinda edições automatizadas em `.parm`/`.params`/`.px4params` antes que a **Fase 2** comece a gerá-los. As **Fases 3, 4 e 5** têm baixa dependência cruzada e alto retorno imediato. A **Fase 6** foi fatiada em **6a** (motor analítico completo em CSV) e **6b** (parsers binários `.ulg`/`.bin`) para isolar risco. A **Fase 7** concentra parsing gramatical complexo em arquivos reais KiCad e fica por último.

---

## 2. Detalhamento das Fases

### Fase 1 — Hooks de Segurança `PreToolUse` (Módulo F, Parte 1)
- **Status:** **Concluída** (`hooks.json` + `scripts/safety_hook.py` + testes `check_hooks_and_safety_gate()` em `scripts/verify_plugin.py`).
- **Objetivo e melhorias cobertas:** implantar *guardrail* ativo de execução (`hooks.json` + script Python *fail-closed*) que intercepta `edit_file`, `write_file` e `run_command` em arquivos de parâmetros de voo (`.parm`, `.param`, `.params`, `.px4params`). Cobre a metade de segurança em runtime do **Módulo F**.
- **Embasamento técnico:**
  - `antigravity-hooks-official.md` (seções *Schema and file format*, *Matcher*, *Timeouts and failure behavior*): define `hooks.json` na raiz `<plugin-root>/hooks.json`, regex exata sobre `edit_file|write_file`, payload `stdin` camelCase (`toolCall.name`, `toolCall.args`), execução relativa ao `<plugin-root>` e o comportamento **fail-open** em erros/exit≠0/timeout.
  - `antigravity-build-plugins-official.md`: confirma que `hooks.json` é empacotado na raiz e que plugins instalados ficam em diretório *read-only*.
- **Gap atual vs. comportamento alvo:** hoje existem apenas regras em texto (`rules/flight-firmware-safety.md`), que não bloqueiam mecanicamente edições perigosas. Alvo: formato **nativo Antigravity** (`hooks.json` na raiz, alinhado ao `plugin.json` v1) interceptando `ARMING_CHECK 0` / `ARMING_CHECK=0` (inclusive `nan`/`inf` e minúsculo) e `CBRK_* != 0` sem marcador dedicado `# PROPS-OFF` / `// PROPS-OFF` no mesmo snippet (`Edits[]` avaliado por item), retornando `{"decision": "force_ask", "reason": "..."}` (ou `deny` em erro interno/schema inválido, sempre com `exit 0`).
- **Arquivos/módulos provavelmente afetados:**
  - *Novos:* `hooks.json`, `scripts/safety_hook.py`.
  - *Atualizados:* `scripts/verify_plugin.py` (testes de contrato JSON/fail-closed), `README.md` (seção de hooks).
- **Fora do escopo:** não implementar ainda `battery_opt.py` nem alterar nenhum dos 5 scripts de cálculo existentes.
- **Riscos, dependências e mitigação:**
  - *Risco principal:* exceção silenciosa virar *fail-open*. *Mitigação:* envolver todo `main()` em `try/except BaseException` que imprime `{"decision": "deny", "reason": "..."}` e retorna `0`.
  - *Risco cross-OS:* ausência de `python3` no PATH ou uso de shell script. *Mitigação:* comando direto com `python3 -B ./scripts/safety_hook.py` e timeout curto (`10 s`).
- **Critérios de aceite verificáveis e validação:**
  1. Teste via `stdin` simulando `write_file` com `ARMING_CHECK 0` sem `PROPS-OFF` retorna `exit 0` e JSON válido com `decision` em `{"deny", "force_ask"}`.
  2. Teste com `PROPS-OFF` no comentário ou edição inofensiva retorna `{"decision": "allow"}`.
  3. Teste com JSON malformado no `stdin` retorna `exit 0` e `{"decision": "deny", ...}` (prova *fail-closed*).
  4. `python3 -B scripts/verify_plugin.py --skip-cli` e `agy plugin validate --strict .` passam com 0 erros/avisos.

---

### Fase 2 — Exportador Gazebo SDF, ROS 2 URDF, PX4 `CA_*` e ArduPilot `.parm` (Módulo A)
- **Status:** **Concluída** (`skills/flight-software-sitl/scripts/uav_export.py` + testes `check_uav_exporter()` em `scripts/verify_plugin.py`).
- **Objetivo e melhorias cobertas:** criar `uav_export.py` para converter um único JSON de especificação do `uav_physics_sim.py` em artefatos `.sdf` (Gazebo Harmonic), `.urdf` (ROS 2), bloco PX4 `CA_ROTOR*` e `.parm` ArduCopter. Cobre integralmente o **Módulo A**.
- **Embasamento técnico:**
  - `Modulo-A-Gazebo-SDF-URDF-Parm.md`: define os parâmetros obrigatórios de `gz::sim::systems::MulticopterMotorModel` (`turningDirection`, `timeConstantUp/Down`, `maxRotVelocity`, `motorConstant`, `momentConstant`, `rotorDragCoefficient`, `rollingMomentCoefficient`), conversão `FRD mm → FLU m` e mapeamento `CA_ROTOR<i>_PX/PY/PZ/KM/CT` + `FRAME_CLASS`/`MOT_THST_HOVER`/`MOT_THST_EXPO`/`MOT_SPIN_ARM`/`BATT_LOW_VOLT`.
  - `NASA-20250010439` (Matt & Altamirano, Seção VI): comprova que coeficientes individuais constantes $C_T, C_Q$ predizem adequadamente dinâmica em *near-hover*, validando o baseline do exportador.
  - `arXiv:2106.08015` (NeuroBEM): alerta que em voo rápido/ágil termos de arrasto e *blade flapping* dominam o erro — portanto `uav_export.py` exportará `motorConstant`, `momentConstant` e também `rotorDragCoefficient` / `rollingMomentCoefficient` com **defaults conservadores comentados no `.sdf` com fonte/racional e faixa de validade**, além de override por parâmetro e flag `--hover-only` para zerá-los.
- **Gap atual vs. comportamento alvo:** `uav_physics_sim.py` já calcula CG, tensor de inércia, `c_tau` e throttle de hover, mas não exporta nenhum artefato para simulador ou autopilot. Alvo: exportação determinística e reproduzível a partir do JSON existente (`example` / `--config`), garantindo consistência de sinal CW/CCW e `inertia` positivo-definida.
- **Arquivos/módulos provavelmente afetados:**
  - *Novo:* `skills/flight-software-sitl/scripts/uav_export.py` (ou nova skill dedicada se preferível — manter sob `flight-software-sitl` reduz dispersão).
  - *Atualizados:* `skills/flight-software-sitl/SKILL.md`, `agents/drone-software.md`, `agents/drone-aero-sim.md`, `scripts/verify_plugin.py`, `README.md`.
- **Fora do escopo:** não alterar equações físicas de `uav_physics_sim.py`; não gerar mundos Gazebo completos com terreno/sensores LiDAR; não exportar modelos VTOL/asa fixa (coberto na Fase 4).
- **Riscos, dependências e mitigação:**
  - *Risco crítico de segurança:* inversão de `spin` CW/CCW ou ordem de motores entre `.sdf`, `CA_ROTOR*` e `.parm` (capotamento na decolagem). *Mitigação:* testes automatizados cruzando o sinal de torque de cada motor nos 3 formatos contra `trim` do `uav_physics_sim.py`.
  - *Dependência:* reutiliza o schema JSON de `uav_physics_sim.py` (`v1.3.6`) via import ou leitura compartilhada.
- **Critérios de aceite verificáveis e validação:**
  1. Exportar presets `quad`, `hex` e `coax` gera XML válido (checável via `xml.etree.ElementTree.fromstring`) para `.sdf` e `.urdf`.
  2. Conversão de posição de rotor satisfaz `x_flu == x_frd/1000`, `y_flu == -y_frd/1000`, `z_flu == -z_frd/1000` com erro `< 1e-9 m`.
  3. Matriz de inércia exportada é simétrica e positivo-definida (`Ixx, Iyy, Izz > 0`, desigualdade triangular válida).
  4. `MOT_THST_HOVER` gerado coincide com `mean(T_i) / T_max_local` (média linearizada de empuxo compatível com `AP_MotorsMulticopter` + `MOT_THST_EXPO`).
  5. `python3 -B scripts/verify_plugin.py --skip-cli` e `agy plugin validate --strict .` passam.

---

### Fase 3 — Otimizador de Pack de Bateria `S × P` (Módulo F, Parte 2)
- **Status:** **Concluída** (`skills/powertrain-budget/scripts/battery_opt.py` + testes `check_battery_optimizer()` em `scripts/verify_plugin.py`).
- **Objetivo e melhorias cobertas:** criar `battery_opt.py` com banco de células reais (`21700`/`18650`), cálculo de fração ótima de massa $\chi^*(\alpha) = \frac{2}{3}(1-\alpha)$, *derating* térmico e estimativa de *voltage sag* e autonomia por configuração `S × P`. Cobre a metade de dimensionamento energético do **Módulo F**.
- **Embasamento técnico:**
  - `Modulo-F-Hooks-Bateria-CI.md`: banco de células (Molicel P42A/P45B/P50B, Samsung 50S, Ampace JP40, Murata VTC6), *derating* térmico (`0 °C`: ~85%, `-20 °C`: ~75–80% + DCIR 2–3×) e derivação analítica $\chi^* = m_{\text{bat}}/m_{\text{total}} \approx 1/3$.
  - `02-Benchmarks-Produtos-Industriais-UAV.md`: valores verificados de datasheet Molicel P45B (4500 mAh / 45 A / ~15 mΩ DCIR / 70 g) e P50B (5000 mAh / 60 A / ~6,5–12,8 mΩ / 71 g).
  - `arXiv:2109.04741` (Bauersfeld & Scaramuzza): valida o uso de resistência interna dependente de carga para prever *voltage sag* dinâmico (**1,3% / 43,1 mV RMSE**), em contraste com modelo puramente linear de Wh.
- **Gap atual vs. comportamento alvo:** `powertrain_calc.py` avalia apenas **um** pack fixo já escolhido pelo usuário (`cells_s`, `capacity_mah`, `c_rating_cont`), sem varredura `S × P` nem catálogo embutido de células nem *derating* térmico de DCIR. Alvo: abordagem **híbrida progressiva** — padrão *out-of-the-box* com **DCIR fixo + $\chi^* \approx 1/3$ + *derating* térmico simples**, mais campo opcional no JSON para coeficientes *gray-box* ($b_0, b_1, b_2$ / `arXiv:2109.04741`) quando calibrados ou medidos via Fase 6.
- **Arquivos/módulos provavelmente afetados:**
  - *Novo:* `skills/powertrain-budget/scripts/battery_opt.py`.
  - *Atualizados:* `skills/powertrain-budget/references/standard-components.md`, `skills/powertrain-budget/SKILL.md`, `scripts/verify_plugin.py`, `README.md`.
- **Fora do escopo:** não implementar modelo eletroquímico completo (PyBaMM / LLI / LAM de `arXiv:2603.12791`), não alterar `hooks.json` da Fase 1 nem quebrar o CLI existente de `powertrain_calc.py`.
- **Riscos, dependências e mitigação:**
  - *Risco de dado de célula desatualizado:* células têm revisões diferentes de DCIR e corte térmico (80 °C). *Mitigação:* marcar no JSON de saída que valores são nominais de referência e permitir `--cell-json` customizado pelo usuário.
  - *Divergência entre DCIR fixo vs. gray-box:* resolvida (Decisão Travada #1) — padrão DCIR fixo + campo opcional *gray-box* no JSON.
- **Critérios de aceite verificáveis e validação:**
  1. Varredura `S × P` com `P45B`/`P50B` rejeita combinações que violem `I_peak_cell > I_cont_max` ou `V_load_min < V_cutoff`.
  2. Em teste sintético de autonomia por varredura de massa mantendo $P \propto m^{3/2}$, o ótimo numérico converge para $\chi^*(\alpha) = \frac{2}{3}(1-\alpha)$: **$33{,}3\% \pm 3\%$** no dimensionamento acoplado ($\alpha = 0{,}50$) e **$66{,}7\% \pm 3\%$** (com joelho de elasticidade marginal $\varepsilon = 50\%$ em $\chi = 33{,}3\%$) para airframe fixo ($\alpha = 0$).
  3. Teste térmico a `-20 °C` reduz capacidade útil para 75–80% e eleva *sag* em ≥2× frente a `25 °C`.
  4. Rejeição limpa de `NaN`/`Inf`/massa negativa (`exit 2`, `allow_nan=False`).
  5. `python3 -B scripts/verify_plugin.py --skip-cli` e `agy plugin validate --strict .` passam.

---

### Fase 4 — Skill e Calculadora de Asa Fixa e VTOL / QuadPlane (Módulo B)
- **Status:** **Concluída** (`skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py` + testes `check_fixed_wing_vtol()` em `scripts/verify_plugin.py`).
- **Objetivo e melhorias cobertas:** adicionar a nova skill `fixed-wing-vtol` com script `fixed_wing_vtol.py` para cálculo de polar parabólica, $V_{\text{stall}}$, $(L/D)_{\max}$, mínima potência ($C_L^{3/2}/C_D$), $V_{\text{Carson}}$, margem estática $SM$, volumes de cauda $V_{ht}/V_{vt}$, orçamento energético VTOL em 4 fases e recomendação de `VT_ARSP_TRANS` / `Q_ASSIST_SPEED`. Cobre integralmente o **Módulo B**.
- **Embasamento técnico:**
  - `Modulo-B-Asa-Fixa-e-VTOL.md`: equações de polar parabólica, autonomia/alcance elétrico, $V_{\text{Carson}} = 3^{1/4} V_{(L/D)\max}$, $SM$ (8–12%), $V_{ht}$ (0,35–0,50), $V_{vt}$ (0,02–0,05) e mapeamento `VT_*`/`Q_*`.
  - `arXiv:2301.12316` (Mathur & Atkins): fundamenta penalidade de arrasto parasita dos motores/booms verticais em cruzeiro e alertas de *windmilling* / *pitch-up* na transição QuadPlane.
  - `arXiv:2609.07665` (Westcott et al.): embasa checklist de separação axial/longitudinal rotor-asa na faixa crítica $J \in [0, 0.25]$, onde motor traseiro *upright* vs. *inverted* altera $L/D$ em cerca de ±4 unidades.
- **Gap atual vs. comportamento alvo:** o plugin é 100% restrito a multirotores (`uav_physics_sim.py` e `powertrain_calc.py` não possuem asa, sustentação, $C_L/C_D$ nem transição). Alvo: calculadora CLI *stdlib* pura cobrindo **Asa Fixa + QuadPlane (*Lift+Cruise*)** na v1, com schema preparado (`"architecture": "fixed_wing" | "quadplane"`) para plugar *tilt-rotor* e *tailsitter* futuramente sem quebra de compatibilidade.
- **Arquivos/módulos provavelmente afetados:**
  - *Novos:* `skills/fixed-wing-vtol/SKILL.md`, `skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py`, `skills/fixed-wing-vtol/references/vtol-aero-and-params.md`.
  - *Atualizados:* `agents/drone-aero-sim.md`, `agents/drone-systems-lead.md`, `scripts/verify_plugin.py`, `README.md`.
- **Fora do escopo:** não implementar controlador MPC completo (`arXiv:2402.07375`) nem WLS-INDI (`arXiv:2503.02158`); não alterar o simulador 6-DOF multirotor `uav_physics_sim.py`.
- **Riscos, dependências e mitigação:**
  - *Risco de erro de baixo Reynolds:* UAVs pequenos operam em $Re$ baixo (50k–400k, faixa testada por Westcott `2609.07665`). *Mitigação:* reportar $Re$ na corda média e alertar quando $Re < 10^5$ sobre validade reduzida de $C_{L,\max}$/$C_{D,0}$ típicos.
  - *Escopo VTOL (QuadPlane vs. Tilt-Rotor/Tailsitter):* resolvido (Decisão Travada #2) — apenas Asa Fixa + QuadPlane na v1, com campo `architecture` extensível.
- **Critérios de aceite verificáveis e validação:**
  1. Verificação analítica fechada: $C_{L,\text{range}} = \sqrt{C_{D,0}/k}$, $C_{L,\text{endurance}} = \sqrt{3 C_{D,0}/k}$ e $V_{\text{Carson}} / V_{(L/D)\max} = 3^{1/4} \approx 1,3161$ (erro `< 1e-4`).
  2. Caso benchmark inspirado no **WingtraOne GEN II** (4,8 kg, 1,25 m) / **Trinity Pro** (5,75 kg, 2,394 m) produz valores plausíveis de $V_{\text{stall}}$, $V_{\text{cruise}}$ e `VT_ARSP_TRANS > V_stall` com margem explícita.
  3. Validação de alerta quando $SM < 5\%$ ou $SM > 20\%$ e rejeição de `AR <= 0`, `oswald_e <= 0` ou `NaN`/`Inf`.
  4. `python3 -B scripts/verify_plugin.py --skip-cli` e `agy plugin validate --strict .` passam.

---

### Fase 5 — Skill e Calculadora de RF Link Budget, Fresnel e EMI/GNSS (Módulo C)
- **Status:** **Concluída** (`skills/rf-link-budget/scripts/rf_link_calc.py` + testes `check_rf_link_budget()` em `scripts/verify_plugin.py`).
- **Objetivo e melhorias cobertas:** adicionar a skill `rf-link-budget` com script `rf_link_calc.py` cobrindo FSPL (ITU-R P.525), margem de *fade*, raio e folga de 60% da 1ª zona de Fresnel, perfis de rádio (ELRS 915/2,4, Crossfire, RFD900x, DJI O3, Microhard pMDDL2450, Doodle Labs RM-2450) e checklist de coexistência RF/GNSS *desense*. Cobre integralmente o **Módulo C**.
- **Embasamento técnico:**
  - `Modulo-C-RF-Link-Budget-EMI.md`: equação FSPL ($20\log_{10} d_{\text{km}} + 20\log_{10} f_{\text{MHz}} + 32,45$), zona de Fresnel $F_1 = 17,32 \sqrt{d_1 d_2 / (f_{\text{GHz}} D)}$, tabelas oficiais ExpressLRS e meta de margem de `15–25 dB`.
  - `02-Benchmarks-Produtos-Industriais-UAV.md`: parâmetros industriais verificados (Microhard `pMDDL2450`: −102,5 dBm @ 4 MHz BPSK 1/2, +30 dBm; Doodle Labs `RM-2450`: +30 dBm; Herelink 1.1: 20 km FCC / 12 km CE).
  - `arXiv:1707.04621` (Khawaja): justifica avisos de multipercurso/*two-ray* e degradação urbana além do FSPL ideal.
  - `arXiv:2405.07611` (Spanghero) e `u-blox ZED-F9P` (`UBX-18010802`): sustentam alertas de vulnerabilidade crítica do GNSS (~−166 dBm) a RFI/*desense* de bordo.
- **Gap atual vs. comportamento alvo:** o plugin não tem nenhuma ferramenta de cálculo de enlace RF nem de zona de Fresnel (apenas menções qualitativas em `drone-hardware`). Alvo: calculadora CLI determinística retornando `FSPL`, `P_rx`, `fade_margin_db`, alcance máximo para margem alvo e `fresnel_60pct_m`.
- **Arquivos/módulos provavelmente afetados:**
  - *Novos:* `skills/rf-link-budget/SKILL.md`, `skills/rf-link-budget/scripts/rf_link_calc.py`, `skills/rf-link-budget/references/rf-profiles-and-emi.md`.
  - *Atualizados:* `agents/drone-hardware.md`, `agents/drone-systems-lead.md`, `scripts/verify_plugin.py`, `README.md`.
- **Fora do escopo:** não implementar *ray tracing*, propagação de terreno DEM/SRTM, nem simulação de antenas/S-parameters; não extrapolar numericamente coeficientes mmWave de `1707.04621` para sub-6 GHz.
- **Riscos, dependências e mitigação:**
  - *Risco regulatório/de campo:* potência máxima legal varia por país (FCC/CE/Anatel) e não é substituída pelo cálculo físico. *Mitigação:* exibir aviso claro de limite EIRP regional quando `tx_power_dbm + tx_gain_dbi` exceder valores típicos ISM.
  - *Zero dependências externas* (`math` puro).
- **Critérios de aceite verificáveis e validação:**
  1. Em `d = 1 km`: FSPL a `915 MHz` = `91,68 dB` (±0,05 dB) e `2400 MHz` = `100,05 dB` (±0,05 dB); dobrar distância aumenta exatamente `+6,02 dB`.
  2. Em `D = 2 km`, `d1 = d2 = 1 km`, `f = 2,4 GHz`: `F1 ≈ 7,91 m` e folga 60% ≈ `4,74 m`.
  3. Teste de regressão com perfil `elrs_915_50hz` (`S_rx = -120 dBm`) e `pmddl2450_4mhz_bpsk` (`S_rx = -102,5 dBm`) retorna status `OK` / `MARGINAL` / `FAIL` coerente com margem `15–25 dB`.
  4. `python3 -B scripts/verify_plugin.py --skip-cli` e `agy plugin validate --strict .` passam.

---

### Fase 6a — Motor Analítico de Logs de Voo (CSV + FFT + `pack_ir` + `INS_HNTCH_*`) (Módulo D, Parte 1)
- **Status:** **Concluída** (`skills/flight-log-analysis/scripts/log_analyzer.py` + testes `check_flight_log_analysis()` em `scripts/verify_plugin.py`).
- **Objetivo e melhorias cobertas:** adicionar a skill `flight-log-analysis` com script `log_analyzer.py` em Python *stdlib* puro focado no **motor analítico completo** sobre **CSV**: cálculo de `VIBE` RMS/clipping, **FFT radix-2 Cooley-Tukey com janela de Hann** (picos 1x/2x/8x), regressão `pack_ir = -ΔV/ΔI` e geração de parâmetros sugeridos `INS_HNTCH_*` / `IMU_GYRO_NF0_*`. Cobre a metade analítica do **Módulo D**.
- **Embasamento técnico:**
  - `Modulo-D-Analise-Logs-ULog-FFT.md`: limiares `VIBE` (`<15` bom, `15–30` moderado, `>30 m/s²` crítico), `INS_HNTCH_MODE` (0–5) e pipeline FFT radix-2 Hann.
  - `arXiv:2308.04326` (Park & Jee): alerta que picos espectrais podem aparecer em **2/rev e 8/rev** por interação rotor-rotor/fuselagem, além do harmônico 1x/*blade-pass* simples.
  - `arXiv:2606.19929` (Petrlík): reforça recomendar `INS_HNTCH_MODE=3` (telemetria ESC/RPM) sempre que disponível no log.
  - `NASA-20250010439` / `arXiv:2303.14573`: usados apenas como referência conceitual dos limites de SysID passivo vs. ativo.
- **Gap atual vs. comportamento alvo:** `frame_transform.py notch` apenas calcula frequências teóricas a partir de RPM/KV informado manualmente — não lê nenhum log real nem executa FFT. Alvo: motor modular *stdlib* puro (`csv`, `cmath`, `math`) que fecha o ciclo *CSV → Diagnóstico → Re-tuning* e expõe interface interna limpa para a Fase 6b.
- **Arquivos/módulos provavelmente afetados:**
  - *Novos:* `skills/flight-log-analysis/SKILL.md`, `skills/flight-log-analysis/scripts/log_analyzer.py`, `skills/flight-log-analysis/references/log-formats-and-thresholds.md`.
  - *Atualizados:* `agents/drone-software.md`, `agents/drone-aero-sim.md`, `scripts/verify_plugin.py`, `README.md`.
- **Fora do escopo:** não implementar ainda *decoders* binários `.ulg`/`.bin` (Fase 6b); não implementar pré-integração MAS/LIO-SAM (`2606.19929`) nem SysID ativo multisseno/MRFT (`20250010439` / `2303.14573`).
- **Riscos, dependências e mitigação:**
  - *Risco de desempenho em séries longas:* limitar janela/decimação opcional na FFT para manter execução rápida sem `numpy`.
  - *Zero dependências externas* (`csv`, `cmath`, `math`).
- **Critérios de aceite verificáveis e validação:**
  1. FFT em Python puro recupera senoide sintética de `120 Hz` (amostrada a `1000 Hz`, com ruído) com erro de pico `< 2 Hz` e atenuação de *leakage* via janela de Hann; detecta picos harmônicos `1x`/`2x`/`8x`.
  2. Regressão `-ΔV/ΔI` em série sintética `BAT` com `R_pack = 0,040 Ω` recupera `pack_ir` com erro `< 5%`.
  3. Classificação `VIBE` aplica corretamente faixas `<15`, `15–30`, `>30 m/s²` e sinaliza `Clip > 0` como prioridade máxima.
  4. Rejeição limpa de CSV inválido / `NaN`/`Inf` (`exit 2`).
  5. `python3 -B scripts/verify_plugin.py --skip-cli` e `agy plugin validate --strict .` passam.

---

### Fase 6b — Decoders Binários PX4 ULog (`.ulg`) e ArduPilot DataFlash (`.bin`) (Módulo D, Parte 2)
- **Status:** **Concluída** (`skills/flight-log-analysis/scripts/binary_log_decoders.py` + `log_analyzer.py` + testes `FL11–FL16` em `scripts/verify_plugin.py`).
- **Objetivo e melhorias cobertas:** adicionar *decoders* binários em Python *stdlib* puro (`struct`) para **PX4 ULog (`.ulg`)** e **ArduPilot DataFlash (`.bin`)**, plugados diretamente no motor analítico entregue na Fase 6a. Conclui o **Módulo D**.
- **Embasamento técnico:**
  - `Modulo-D-Analise-Logs-ULog-FFT.md`: layout binário oficial ULog (magic `0x55 0x4C 0x6F 0x67 0x01 0x12 0x35`, v1, `uint64_t` timestamp µs) e mensagens DataFlash (`FMT`, `VIBE`, `IMU`, `BAT`, `XKF4`).
- **Gap atual vs. comportamento alvo:** após a Fase 6a, apenas CSV é aceito. Alvo: streaming incremental de `.ulg`/`.bin` convertendo `IMU`/`VIBE`/`BAT`/`XKF4` para o mesmo pipeline FFT/`pack_ir`/`INS_HNTCH_*` sem `pyulog`/`pymavlink`.
- **Arquivos/módulos provavelmente afetados:**
  - *Atualizados:* `skills/flight-log-analysis/scripts/log_analyzer.py` (ou submódulos *stdlib* internos sob `scripts/`), `skills/flight-log-analysis/SKILL.md`, `scripts/verify_plugin.py`, `README.md`.
- **Fora do escopo:** não duplicar lógica matemática da Fase 6a; não adicionar dependências externas.
- **Riscos, dependências e mitigação:**
  - *Risco alto de variação de esquema binário e memória:* logs reais têm dezenas de MB e formatos `FMT` dinâmicos. *Mitigação:* streaming incremental via `struct`, proteção contra arquivos truncados/corrompidos (sem `MemoryError`) e rejeição limpa de magic bytes inválidos.
- **Critérios de aceite verificáveis e validação:**
  1. Fixtures binários sintéticos mínimos (`.ulg` com header válido e `.bin` com `FMT`/`IMU`/`VIBE`/`BAT`) produzem resultados equivalentes ao CSV correspondente na Fase 6a.
  2. Magic bytes inválidos ou payloads truncados falham limpo com `exit 2` e `Error:` (sem traceback cru).
  3. `python3 -B scripts/verify_plugin.py --skip-cli` e `agy plugin validate --strict .` passam.

---

### Fase 7 — Auditor Automatizado de KiCad via S-Expression (Módulo E)
- **Status:** **Concluída** (`skills/pcb-hardware-review/scripts/kicad_audit.py` + testes `check_kicad_audit()` `KA01–KA11` em `scripts/verify_plugin.py`).
- **Objetivo e melhorias cobertas:** adicionar `kicad_audit.py` em Python *stdlib* puro para parsear arquivos reais `.kicad_sch` e `.kicad_pcb` (KiCad 6+) e auditar automaticamente: pull-ups I²C cumulativos, largura de trilha de potência/vias, desacoplamento `VDDA`/STM32, distância de `MountingHole` em carbono até nets `VBAT+`, e verificações de conectores/RF/CAN. Cobre integralmente o **Módulo E**.
- **Embasamento técnico:**
  - `Modulo-E-Auditor-KiCad-SExpr.md`: gramática S-expr (`segment`, `via`, `footprint`, `pad`, `zone`, `symbol`, `global_label`), em mm e UTF-8.
  - `TI-SLVA689-I2C-Pullup-Calculation.pdf`: equações $R_{P(\min)}/R_{P(\max)}$ com paralelo equivalente cumulativo $R_{eq}$ em `SCL`/`SDA` (benchmark oficial: exemplo Fast-mode **966,67 Ω – 1,77 kΩ**).
  - `DS-009` / `DS-010`: **1,5 kΩ de pull-up embutido no autopilot** (crítico para detectar violação de $R_{P(\min)}$ quando somado a pull-ups externos!), controle de impedância `50 Ω` SE / `90 Ω` USB / `100 Ω` Ethernet e pinagem JST-GH.
  - `STM32-AN4488-Hardware-Development.pdf` (Rev 7): `100 nF` por pino `VDD`, **`100 nF + 1 µF` em `VDDA`** (+ *ferrite bead* opcional) e regras de pino/regulador (`VCAP1/2`, `PA0`) **restritas a STM32F4** (detectado pelo símbolo no `.kicad_sch` ou via `--mcu`), mantendo as demais regras universais e respeitando diferenças de pull-ups/barramento entre `DS-009`/`DS-010` e `DS-012`/`DS-020` para evitar falsos positivos.
  - `u-blox-ZED-F9P-Integration-Manual-UBX-18010802.pdf` (Seção 8.9): alerta de linha RF `50 Ω`, ESD de baixa capacitância (`PESD0402-140`, 0,25 pF) e separação de ruído digital/DC-DC.
- **Gap atual vs. comportamento alvo:** `pcb_trace_calc.py` já tem as fórmulas analíticas (`trace`, `i2c`, `divider`, `shunt`), mas exige digitação manual dos parâmetros — não lê arquivos KiCad reais. Alvo: parser S-expr *stdlib* puro que alimenta as mesmas regras diretamente sobre `.kicad_sch`/`.kicad_pcb` com relatório estruturado (`PASS`/`WARN`/`FAIL`).
- **Arquivos/módulos provavelmente afetados:**
  - *Novo:* `skills/pcb-hardware-review/scripts/kicad_audit.py`.
  - *Atualizados:* `skills/pcb-hardware-review/SKILL.md`, `skills/pcb-hardware-review/references/drone-bus-specs.md`, `agents/drone-hardware.md`, `scripts/verify_plugin.py`, `README.md`.
- **Fora do escopo:** não modificar arquivos KiCad automaticamente (somente leitura/auditoria); não substituir DRC/ERC completo do KiCad (`kicad-cli`); não codificar pinagens gráficas não verificadas de `DS-012`/`DS-020`.
- **Riscos, dependências e mitigação:**
  - *Risco alto de complexidade gramatical:* arquivos `.kicad_pcb` reais têm dezenas de milhares de linhas e strings escapadas/multilinha; além disso, regras `AN4488` são específicas de **STM32F4** (Decisão Travada #5). *Mitigação:* tokenizador iterativo (não recursivo — evita `RecursionError`) com testes em fixtures sintéticos mínimos cobrindo aspas escapadas e parênteses desbalanceados.
  - *Inconsistência editorial em `DS-009`:* não inferir escala de `VOLTAGE` a partir do erro tipográfico `"0-50A"` no texto extraído.
- **Critérios de aceite verificáveis e validação:**
  1. Fixture `.kicad_sch` com dois pull-ups de `1,5 kΩ` em `SDA`/`SCL` (FC + módulo externo → `Req = 750 Ω`) é sinalizado como `FAIL` contra o limite `RP(min) ≈ 966,7 Ω` do exemplo `TI SLVA689`.
  2. Fixture `.kicad_sch` STM32F4 sem `100 nF + 1 µF` em `VDDA` gera `WARN`/`FAIL`; com ambos + ferrite gera `PASS`.
  3. Fixture `.kicad_pcb` com trilha `VBAT` subdimensionada ou pad `VBAT+` muito próximo de `MountingHole` gera achado acionável com coordenadas `(x, y)` em mm.
  4. Rejeição limpa de S-expression malformada/parênteses abertos (`exit 2`, sem traceback cru).
  5. `python3 -B scripts/verify_plugin.py --skip-cli` e `agy plugin validate --strict .` passam.

---

## 3. Sugestões Opcionais (Fora do Escopo Atual)

Ideias úteis identificadas diretamente nos trabalhos de referência que **não** fazem parte do escopo principal A–F e ficam registradas para avaliação futura (`v2.1+`):

1. **Efeito solo total e parcial (IGE/IPGE) em `uav_physics_sim.py`:** adicionar fator corretivo de empuxo/potência em baixa altura e alerta de desbalanceamento próximo a bordas, baseado em `NASA-20230007525` (Caprace & Yoon).
2. **Presets industriais calibrados de validação:** incorporar JSONs prontos de *T-Motor U8 II Pro + G27×8.8* (tabela oficial completa em `02-Benchmarks`), *Hobbywing XRotor X8 G2*, *Freefly Alta X*, *DJI Matrice 350 RTK* e *WingtraOne GEN II* como suíte de regressão física.
3. **Indicador de estresse/degradação transitória de bateria (LLI/LAM proxy):** estender `battery_opt.py` ou `log_analyzer.py` com índice qualitativo de severidade de transientes de corrente inspirado em `arXiv:2603.12791` (Kim et al.), sem embarcar solver eletroquímico pesado.
4. **Detecção de RFI/*jamming* GNSS em logs:** extrair `UBX-MON-RF` / `C/N0` / `AGC` no `log_analyzer.py` para diagnosticar *desense* ou interferência externa, baseado em `arXiv:2405.07611` (Spanghero et al.) e `u-blox ZED-F9P` (`UBX-18010802`).
5. **Diagnóstico de prontidão para pré-integração RPM (MAS) e SysID ativo:** auditar taxa/qualidade de telemetria RPM de ESCs para estimadores avançados (`arXiv:2606.19929`) e adicionar subcomando futuro para análise de excitações multisseno/MRFT (`NASA-20250010439`, `arXiv:2303.14573`).
6. **Regras de *Payload Bus* e *Radio Interface* no `kicad_audit.py`:** checar circuitos de *hot-swap* (`SENSE_SUPPLY` 1 MΩ, 220 Ω IO) de `DS-014` e envelope/alimentação 10–20 V de `DS-017`.

---

## 4. Decisões Travadas e Escopo Consolidado

Restrição geral aprovada para todas as fases: **Python 3 *stdlib* puro** em todos os scripts (zero dependências externas de runtime).

1. **Fase 3 (`battery_opt.py`):** abordagem **híbrida progressiva** — padrão *out-of-the-box* com DCIR fixo + $\chi^* \approx 1/3$ + *derating* térmico simples, mais campo opcional no JSON para coeficientes *gray-box* ($b_0, b_1, b_2$ / `arXiv:2109.04741`) quando calibrados ou medidos via Fase 6.
2. **Fase 4 (`fixed-wing-vtol`):** apenas **Asa Fixa + QuadPlane (*Lift+Cruise*)** na v1, com schema preparado (`"architecture": "fixed_wing" | "quadplane"`) para plugar *tilt-rotor* e *tailsitter* futuramente sem quebra de compatibilidade.
3. **Fase 2 (`uav_export.py`):** exportar `motorConstant`, `momentConstant` e também `rotorDragCoefficient` / `rollingMomentCoefficient` com **defaults conservadores comentados no `.sdf` com fonte/racional e faixa de validade**, oferecendo override por parâmetro e flag `--hover-only` para zerá-los.
4. **Fase 1 (`hooks.json`):** formato **nativo Antigravity** na raiz, alinhado ao `plugin.json` v1, com suporte a `force_ask` e validação via `agy plugin validate --strict .`.
5. **Fase 7 (`kicad_audit.py`):** restringir regras de pino/regulador da `AN4488` (`VCAP1/2`, `PA0`) a **STM32F4** (detectado pelo símbolo no `.kicad_sch` ou via `--mcu`), mantendo as demais regras universais (observando diferenças de pull-ups/barramento entre `DS-009`/`DS-010` e `DS-012`/`DS-020` para evitar falsos positivos).
6. **Fase 6 (`log_analyzer.py`):** fatiar em **Fase 6a** (motor analítico completo em *stdlib* puro: CSV + FFT radix-2 Hann + picos 1x/2x/8x + `VIBE` + `pack_ir` + `INS_HNTCH_*`) e **Fase 6b** (*decoders* binários `.ulg` e `.bin` plugados no mesmo motor).
