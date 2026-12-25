> **Status:** Historical engineering reference record (`v1.3.6 → v2.0.0`, completed and superseded by **`v2.1.0`**). Preserved in Portuguese at its original path and section numbering for parameter provenance citations in `skills/*/scripts/*.py`.

# Análise Técnica das Referências — `drone-engineering`

> **Data da análise:** 2026-12-24  
> **Escopo:** Auditoria somente leitura dos **39 arquivos** do acervo de referência `drone-engineering/` (documentos de pesquisa Fase 2, padrões oficiais, manuais e artigos científicos), em relação ao estado atual da raiz do repositório `drone-engineering-plugin` (`v1.3.6`).

---

## 1. Escopo, Metodologia de Inspeção e Estado do Repositório

### 1.1 Metodologia e Nota de Transparência sobre Legibilidade
- A árvore completa do acervo de referência `drone-engineering/` foi conferida integralmente, confirmando **39 arquivos** no total.
- **15 arquivos textuais (`.md` / `.json`)** foram lidos diretamente em UTF-8.
- **24 arquivos PDF** foram auditados com `pdfinfo` e `pdftotext` (contagem de páginas, tamanho e extração de texto pesquisável).
- **Resultado de legibilidade:** **39/39 arquivos legíveis** (0 arquivos corrompidos, criptografados ou PDFs digitalizados sem camada de texto).

> **Limites reais da extração automatizada (sem suposições):**
> 1. **Figuras, diagramas e curvas plotadas:** esquemas de pinagem gráfica, desenhos mecânicos e gráficos em `DS-009`..`DS-020`, `u-blox ZED-F9P` e nos artigos PDF tiveram apenas seu texto pesquisável, legendas e tabelas extraíveis analisados. Nenhum número foi inferido visualmente de curvas ou diagramas sem texto.
> 2. **Referência externa não espelhada:** `NASA/TM-2018-219895` (*Aerodynamics and Aeroacoustic Sources of a Coaxial Rotor*, Natasha Lydia Schatzman, NASA Ames, 2018, PDF de 72,8 MB) **não** está armazenado como PDF em `drone-engineering` devido ao tamanho — aparece apenas como link verificado NTRS (`https://ntrs.nasa.gov/citations/20180003216`) dentro de `01-Artigos-Academicos-Aerodinamica-VTOL-SysID-RF-Bateria.md` e `catalogo-artigos-e-industria.json`. Portanto, nenhuma métrica interna do PDF é atribuída a ele nesta análise.

### 1.2 Estado Atual do Repositório (`v1.3.6`)
Inspeção estrutural da raiz do repositório `drone-engineering-plugin`:
- **Política tecnológica:** Python 3 *stdlib* puro (zero dependências externas de runtime), validação determinística com `allow_nan=False` e código de saída `2` para erros de entrada.
- **Manifesto e CI:** `plugin.json` (`v1.3.6`, schema `https://antigravity.google/schemas/v1/plugin.json`), `.github/workflows/ci.yml` executando `python3 -B scripts/verify_plugin.py --skip-cli` em `ubuntu-latest` com Python 3.12.
- **Scripts existentes (3.435 LOC nos 5 scripts + 660 LOC no verificador):**
  - `skills/uav-flight-physics-sim/scripts/uav_physics_sim.py` (`1636 LOC`): `imports: argparse, csv, json, math, sys, typing`. Subcomandos: `example`, `trim`, `payload-sweep`, `speed-sweep`, `sim` (6-DOF RK4, Glauert, interferência de esteira, *voltage sag*, limites de motor/bateria/RPM/Mach).
  - `skills/flight-software-sitl/scripts/frame_transform.py` (`501 LOC`): `vec`, `quat`, `euler`, `board-rot`, `lla`, `notch`.
  - `skills/powertrain-budget/scripts/powertrain_calc.py` (`446 LOC`): orçamento de massa, AUW, TWR ajustado por ISA, *motor-out*, *disk loading*, tempo de voo, AWG e conectores.
  - `skills/pcb-hardware-review/scripts/pcb_trace_calc.py` (`398 LOC`): `trace` (IPC-2221/IPC-2152, vias, *clearance*), `i2c`, `divider`, `shunt`.
  - `skills/structural-airframe-analysis/scripts/arm_cg_calc.py` (`394 LOC`): `cg` (3D CG + inércia eixos paralelos) e `arm` (flexão/torção, deflexão, 1ª frequência natural).
  - `scripts/verify_plugin.py` (`660 LOC`): validação de manifesto, links, frontmatter, compilação e smoke tests das 5 calculadoras.
- **Agentes e Regras:** 5 agentes (`drone-systems-lead`, `drone-structural`, `drone-hardware`, `drone-aero-sim`, `drone-software`) e 3 regras *glob-scoped* (`cad-dfm-hygiene.md`, `flight-firmware-safety.md`, `kicad-pcb-safety.md`).
- **Lacunas confirmadas frente aos Módulos A–F:** ausência de `hooks.json`, ausência de exportador SDF/URDF/`.parm`/`CA_*`, ausência de suporte a asa fixa e VTOL, ausência de calculadora RF/Fresnel/EMI, ausência de parser/FFT de logs (`.ulg`/`.bin`/CSV) e ausência de parser S-expression KiCad (`.kicad_sch`/`.kicad_pcb`).

---

## 2. Inventário Completo dos 39 Arquivos em `drone-engineering/`

### Grupo A — Dossiês e Catálogos Internos (13 arquivos)
| # | Caminho relativo em `drone-engineering/` | Tipo | Status de legibilidade |
|---:|---|---|---|
| 1 | `pesquisa-fase2/00-INDICE-MESTRE-FONTES.md` | Markdown | Legível (texto UTF-8) |
| 2 | `pesquisa-fase2/fontes-catalogo.json` | JSON (29 URLs) | Legível (texto UTF-8) |
| 3 | `pesquisa-fase2/Modulo-A-Gazebo-SDF-URDF-Parm.md` | Markdown | Legível (texto UTF-8) |
| 4 | `pesquisa-fase2/Modulo-B-Asa-Fixa-e-VTOL.md` | Markdown | Legível (texto UTF-8) |
| 5 | `pesquisa-fase2/Modulo-C-RF-Link-Budget-EMI.md` | Markdown | Legível (texto UTF-8) |
| 6 | `pesquisa-fase2/Modulo-D-Analise-Logs-ULog-FFT.md` | Markdown | Legível (texto UTF-8) |
| 7 | `pesquisa-fase2/Modulo-E-Auditor-KiCad-SExpr.md` | Markdown | Legível (texto UTF-8) |
| 8 | `pesquisa-fase2/Modulo-F-Hooks-Bateria-CI.md` | Markdown | Legível (texto UTF-8) |
| 9 | `pesquisa-fase2/artigos-e-industria/00-RESUMO-EXECUTIVO-ARTIGOS-E-INDUSTRIA.md` | Markdown | Legível (texto UTF-8) |
| 10 | `pesquisa-fase2/artigos-e-industria/01-Artigos-Academicos-Aerodinamica-VTOL-SysID-RF-Bateria.md` | Markdown | Legível (texto UTF-8) |
| 11 | `pesquisa-fase2/artigos-e-industria/02-Benchmarks-Produtos-Industriais-UAV.md` | Markdown | Legível (texto UTF-8) |
| 12 | `pesquisa-fase2/artigos-e-industria/03-Padroes-Industriais-Pixhawk-DroneCAN-GNSS.md` | Markdown | Legível (texto UTF-8) |
| 13 | `pesquisa-fase2/artigos-e-industria/catalogo-artigos-e-industria.json` | JSON (38 fontes) | Legível (texto UTF-8) |

### Grupo B — Especificações Oficiais Antigravity (2 arquivos)
| # | Caminho relativo em `drone-engineering/` | Tipo | Status de legibilidade |
|---:|---|---|---|
| 14 | `pesquisa-fase2/referencias-oficiais/antigravity-hooks-official.md` | Markdown (596 linhas) | Legível (texto UTF-8) |
| 15 | `pesquisa-fase2/referencias-oficiais/antigravity-build-plugins-official.md` | Markdown (801 linhas) | Legível (texto UTF-8) |

### Grupo C — Padrões, Application Notes e Manuais em PDF (9 arquivos)
| # | Caminho relativo em `drone-engineering/` | Páginas | Tamanho | Chars extraídos | Status |
|---:|---|---:|---:|---:|---|
| 16 | `pesquisa-fase2/referencias-oficiais/DS-009-Pixhawk-Connector-Standard.pdf` | 12 | 0,24 MB | 6.831 | Legível (PDF pesquisável) |
| 17 | `pesquisa-fase2/referencias-oficiais/TI-SLVA689-I2C-Pullup-Calculation.pdf` | 6 | 0,36 MB | 9.102 | Legível (PDF pesquisável) |
| 18 | `pesquisa-fase2/referencias-oficiais/STM32-AN4488-Hardware-Development.pdf` | 50 | 1,19 MB | 73.775 | Legível (PDF pesquisável) |
| 19 | `pesquisa-fase2/artigos-e-industria/pdfs-padroes-e-datasheets/DS-010-Pixhawk-Autopilot-Bus-Standard.pdf` | 19 | 3,40 MB | 12.025 | Legível (PDF pesquisável) |
| 20 | `pesquisa-fase2/artigos-e-industria/pdfs-padroes-e-datasheets/DS-012-Pixhawk-Autopilot-v6X-Standard.pdf` | 21 | 3,64 MB | 15.043 | Legível (PDF pesquisável) |
| 21 | `pesquisa-fase2/artigos-e-industria/pdfs-padroes-e-datasheets/DS-014-Pixhawk-Payload-Bus-Standard.pdf` | 14 | 1,35 MB | 16.413 | Legível (PDF pesquisável) |
| 22 | `pesquisa-fase2/artigos-e-industria/pdfs-padroes-e-datasheets/DS-017-Pixhawk-Radio-Interface-Standard.pdf` | 9 | 0,48 MB | 6.611 | Legível (PDF pesquisável) |
| 23 | `pesquisa-fase2/artigos-e-industria/pdfs-padroes-e-datasheets/DS-020-Pixhawk-Autopilot-v6X-RT-Standard.pdf` | 30 | 3,35 MB | 32.295 | Legível (PDF pesquisável) |
| 24 | `pesquisa-fase2/artigos-e-industria/pdfs-padroes-e-datasheets/u-blox-ZED-F9P-Integration-Manual-UBX-18010802.pdf` | 114 | 9,48 MB | 232.607 | Legível (PDF pesquisável) |

### Grupo D — Artigos Científicos e Relatórios NASA em PDF (15 arquivos)
| # | Caminho relativo em `drone-engineering/` | Páginas | Tamanho | Chars extraídos | Status |
|---:|---|---:|---:|---:|---|
| 25 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-1707.04621-Khawaja-UAV-Air-to-Ground-RF-Channel.pdf` | 5 | 0,79 MB | 23.737 | Legível (PDF pesquisável) |
| 26 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2106.08015-NeuroBEM-Quadrotor-Aerodynamics.pdf` | 11 | 7,58 MB | 57.163 | Legível (PDF pesquisável) |
| 27 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2109.04741-Bauersfeld-Range-Endurance-Battery-Multicopters.pdf` | 8 | 0,51 MB | 47.836 | Legível (PDF pesquisável) |
| 28 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2301.12316-Mathur-Atkins-QuadPlane-Wind-Tunnel.pdf` | 38 | 10,28 MB | 79.120 | Legível (PDF pesquisável) |
| 29 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2303.14573-Peringal-Relay-SysID-UAV.pdf` | 9 | 7,40 MB | 42.886 | Legível (PDF pesquisável) |
| 30 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2308.04326-Park-Jee-Quadcopter-Wake-OpenFOAM.pdf` | 36 | 12,35 MB | 55.324 | Legível (PDF pesquisável) |
| 31 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2402.07375-Chen-Scherer-TiltRotor-VTOL-MPC.pdf` | 19 | 2,88 MB | 51.892 | Legível (PDF pesquisável) |
| 32 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2405.07611-Spanghero-GNSS-Interference-UAV.pdf` | 10 | 5,65 MB | 47.576 | Legível (PDF pesquisável) |
| 33 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2503.02158-Ma-Smeur-deCroon-TiltRotor-Tailsitter.pdf` | 8 | 9,37 MB | 37.735 | Legível (PDF pesquisável) |
| 34 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2603.12791-Kim-Battery-Health-Quadrotors.pdf` | 8 | 1,51 MB | 36.957 | Legível (PDF pesquisável) |
| 35 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2606.19929-Petrlik-Motor-RPM-Preintegration-EKF.pdf` | 18 | 10,29 MB | 89.612 | Legível (PDF pesquisável) |
| 36 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/arXiv-2609.07665-Westcott-Propeller-Wing-eVTOL-Transition.pdf` | 44 | 10,66 MB | 97.141 | Legível (PDF pesquisável) |
| 37 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/NASA-20230007525-Caprace-Yoon-Quadrotor-Ground-Effect.pdf` | 20 | 2,27 MB | 63.380 | Legível (PDF pesquisável) |
| 38 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/NASA-20250010439-Octocopter-Hover-SysID-Multisine.pdf` | 42 | 5,37 MB | 99.649 | Legível (PDF pesquisável) |
| 39 | `pesquisa-fase2/artigos-e-industria/pdfs-artigos-cientificos/NASA-TM-20250007320-Shirazi-Multirotor-Wake-CHARM.pdf` | 126 | 15,00 MB | 153.957 | Legível (PDF pesquisável) |

---

## 3. Síntese Técnica Objetiva por Trabalho Legível

### 3.1 Artigos Científicos e Relatórios NASA (Grupo D — 15 PDFs)

#### D.1 `arXiv-2106.08015-NeuroBEM-Quadrotor-Aerodynamics.pdf`
- **Identificação e problema:** *NeuroBEM: Hybrid Aerodynamic Quadrotor Model* — Bauersfeld, Kaufmann, Foehn, Sun, Scaramuzza (UZH, RSS 2021). Resolve o erro crescente de modelos puramente analíticos (curvas quadráticas estáticas) e a baixa generalização de modelos *black-box* em voo ágil de quadricópteros.
- **Abordagem técnica:** Fusão híbrida de *Blade Element Momentum Theory* (BEMT, primeiros princípios) com rede neural temporal residual (TCN) que prediz forças e torques residuais não modelados a partir de comandos $\Omega_{k,\text{cmd}}$ e histórico cinemático.
- **Métricas / benchmarks:** Avaliado em *motion-capture* de grande porte até **65 km/h**; redução **>50%** no RMSE posicional em trajetória não vista frente ao estado da arte analítico e *black-box*.
- **Limitações / pré-requisitos:** Requer dataset real em *motion-capture* e treinamento de TCN (não viável diretamente em Python *stdlib* puro sem coeficientes pré-ajustados); o artigo questiona explicitamente onde o modelo quadrático simples falha.
- **Aplicabilidade (Módulos A–F):** Módulo A — justifica manter o núcleo físico auditável ao exportar `motorConstant`/`momentConstant`, mas sinalizar necessidade de `rotorDragCoefficient` e `rollingMomentCoefficient` não-nulos em simulações de alta velocidade no Gazebo Harmonic.

#### D.2 `arXiv-2109.04741-Bauersfeld-Range-Endurance-Battery-Multicopters.pdf`
- **Identificação e problema:** *Range, Endurance, and Optimal Speed Estimates for Multicopters* — Bauersfeld, Scaramuzza (UZH, IEEE RA-L 2022, preprint set/2021). Resolve a imprecisão de estimativas de alcance, autonomia e velocidade ótima que tratam a bateria como reservatório linear ideal.
- **Abordagem técnica:** Acopla BEMT + modelo elétrico de motor + **modelo *gray-box* de bateria**, cuja resistência interna varia com potência média e capacidade: $R_0(\bar{P}_{\text{cell}}, C_{\text{cell}}) = \max(b_0 + b_1 \bar{P}_{\text{cell}} + b_2 C_{\text{cell}}, R_{\min})$. Também apresenta versão analítica simplificada (*pen-and-paper algorithm*).
- **Métricas / benchmarks:** Erro relativo de tensão de apenas **1,3% (43,1 mV RMSE)** sob perfis de potência não constantes; valida velocidades ótimas de alcance em plataformas reais (ex.: 4S 1.8 Ah / 5.1" a 11,0 m/s e 6S 5.1 Ah / 12" a 16,5 m/s).
- **Limitações / pré-requisitos:** Parâmetros $b_0, b_1, b_2, R_{\min}$ requerem identificação/calibração por família de célula; o algoritmo *pen-and-paper* assume voo retilíneo a velocidade constante.
- **Aplicabilidade (Módulos A–F):** Módulo F (`battery_opt.py`) — embasa a evolução de `powertrain_calc.py` de `pack_ir` estático para estimativa com *voltage sag* dependente de carga e validação de autonomia por velocidade ótima.

#### D.3 `arXiv-2301.12316-Mathur-Atkins-QuadPlane-Wind-Tunnel.pdf`
- **Identificação e problema:** *Wind Tunnel Testing and Aerodynamic Characterization of a QuadPlane Uncrewed Aircraft System* — Mathur (UMich), Atkins (Virginia Tech), 2023. Resolve a falta de dados experimentais multimodo (hover, transição, cruzeiro) para aeronaves híbridas QuadPlane eVTOL.
- **Abordagem técnica:** Ensaios sistemáticos em túnel de vento de um protótipo com asa, empenagem, motor *puller* e 4 motores verticais *pusher*; ajuste polinomial de $C_L, C_D, C_M, C_{SF}, C_{rm}, C_{ym}$ e mapas de empuxo dinâmico vs. ângulo de ataque da hélice $\alpha_p$ e velocidade $V_a$.
- **Métricas / benchmarks:** Em $V_a = 15\text{ m/s}$, empuxo líquido positivo só ocorre em throttle **≥50%** (abaixo ocorre *windmilling* com empuxo negativo). Demonstra aumento de arrasto, queda de empuxo dinâmico em fluxo cruzado e momento natural de *pitch-up* quando motores verticais giram em escoamento livre.
- **Limitações / pré-requisitos:** Reflexão de *downwash* nas paredes do túnel de vento inflou empuxo medido em alto $\alpha_p$ e $V_a = 0\text{ m/s}$ comparado ao teste estático livre; coeficientes são específicos da geometria testada.
- **Aplicabilidade (Módulos A–F):** Módulo B (`fixed-wing-vtol`) — fundamenta penalidades de $C_{D,0}$ e margem de velocidade na transição (`VT_ARSP_TRANS`, `Q_ASSIST_SPEED`) além da polar parabólica idealizada.

#### D.4 `arXiv-2303.14573-Peringal-Relay-SysID-UAV.pdf`
- **Identificação e problema:** *Relay-based identification of Aerodynamic and Delay Sensor Dynamics with applications for Unmanned Aerial Vehicles* — Peringal, Chehadeh, Boiko, Zweiri (KUCARS, 2023). Resolve o alto custo de identificação em laboratório e a falta de estimativa embarcada de atrasos de sensores ($\tau_{\text{imu}}, \tau_{\text{pos}}$).
- **Abordagem técnica:** *Modified Relay Feedback Test* (MRFT) para gerar ciclos limite estáveis combinados ao *Locus of the Perturbed Relay System* (LPRS), explorando propriedades de homogeneidade para identificar dinâmica aerodinâmica e atraso de sensor/propulsão em tempo real.
- **Métricas / benchmarks:** Teste de voo dura poucos segundos; computação média de **0,2 s** em computador embarcado; compara acurácia e quantificação de incerteza frente a PEM/MLE/OLS (ex.: exemplo MRFT com $\beta=-0,7$ e sensibilidade de desvio-padrão).
- **Limitações / pré-requisitos:** Exige **excitação ativa em malha fechada** (não aplicável diretamente a logs passivos de voo normal); pressupõe estrutura linear/tempo-atraso ao redor do ponto de operação.
- **Aplicabilidade (Módulos A–F):** Módulo D — referência teórica para diagnóstico de *delay*/atraso de malha e futura extensão opcional de SysID ativo (fora do escopo inicial passivo).

#### D.5 `arXiv-2308.04326-Park-Jee-Quadcopter-Wake-OpenFOAM.pdf`
- **Identificação e problema:** *Numerical Study on Interactional Aerodynamics of a Quadcopter in Hover with Overset Mesh in OpenFOAM* — Park, Jee (GIST, 2023). Resolve a compreensão de estruturas vorticais não-estacionárias causadas por interação rotor-rotor e rotor-fuselagem em pairado.
- **Abordagem técnica:** Simulação CFD instacionária com malha sobreposta (*overset mesh*) em OpenFOAM comparando quadricóptero completo vs. rotor isolado, seguida de análise de Fourier dos carregamentos por revolução.
- **Métricas / benchmarks:** Vórtices de ponta se fundem em estruturas em forma de **$\Omega$**; pico de empuxo em $\Psi \approx 150^\circ$ (pós-interação rotor-rotor em $\Psi \approx 135^\circ$) e vale em $\Psi \approx 90^\circ$ (*download* na fuselagem). Flutuação dominante do veículo: **2/rev**, seguida por **8/rev** (não 4/rev).
- **Limitações / pré-requisitos:** Custo computacional elevado de CFD; resultado específico para um quadricóptero típico em hover (sem voo de avanço nem vento).
- **Aplicabilidade (Módulos A–F):** Módulo D (FFT pode exibir harmônicos acoplados **2/rev e 8/rev** além do *blade-pass* simples) e Módulo A (consciência de que interação com fuselagem gera flutuação não-estacionária não capturada por $k_F$ constante).

#### D.6 `arXiv-2402.07375-Chen-Scherer-TiltRotor-VTOL-MPC.pdf`
- **Identificação e problema:** *A Unified MPC Strategy for a Tilt-rotor VTOL UAV Towards Seamless Mode Transitioning* — Chen, Hu, Geng, Bai, Mousaei, Scherer (CMU / PSU, AIAA SciTech 2024). Elimina a necessidade de múltiplos controladores e *hard mode-switching* em VTOLs *tilt-rotor*.
- **Abordagem técnica:** Formulação unificada de MPC sobre um *tilt-rotor* com 4 rotores/inclinações independentes, asas + braços com perfil aerofólio e superfícies de controle, alocando todos os atuadores de forma consistente.
- **Métricas / benchmarks:** Em simulador customizado, supera controladores PID em transições contínuas aceleração/desaceleração, curvas coordenadas e recuperação após falha de servo ou motor.
- **Limitações / pré-requisitos:** Validação **apenas em simulação** (sem ensaio em túnel de vento ou voo real no artigo); depende de solver MPC embarcado e mecanismos de *tilt* independentes (mais complexos mecanicamente que QuadPlane).
- **Aplicabilidade (Módulos A–F):** Módulo B — serve como referência arquitetural caso o módulo VTOL inclua alocação/transição de *tilt-rotors*, mas não substitui parametrização QuadPlane nativa de PX4/ArduPilot.

#### D.7 `arXiv-2405.07611-Spanghero-GNSS-Interference-UAV.pdf`
- **Identificação e problema:** *Uncovering GNSS Interference with Aerial Mapping UAV* — Spanghero, Geib, Panier, Papadimitratos (KTH / Wingtra AG, 2024). Resolve detecção e localização aérea de fontes de interferência RF (RFI / *jamming*) que ameaçam sinais GNSS de baixíssima potência.
- **Abordagem técnica:** Embarca detecção/análise de espectro RFI em um UAV VTOL de mapeamento (Wingtra), combinando varredura aérea de múltiplas posições para estimar direção e posição de emissores.
- **Métricas / benchmarks:** Localização de múltiplas fontes RFI dentro de **~25 m**; em ventos cruzados **<3 m/s**, manutenção de posição GNSS+INS apresentou erro médio de **0,05 m** ($\sigma = 0,142\text{ m}$).
- **Limitações / pré-requisitos:** Geometria dos pontos de levantamento gera elipses de erro degeneradas em direções colineares; sensível a condições de operação GNSS-degradado/vento.
- **Aplicabilidade (Módulos A–F):** Módulo C (`rf-link-budget`) e Módulo E — reforça severidade de *desense* GNSS por emissões espúrias de bordo (VTX/ESC/conversores DC-DC) e justifica regras de isolamento EMI e monitoramento de RFI.

#### D.8 `arXiv-2503.02158-Ma-Smeur-deCroon-TiltRotor-Tailsitter.pdf`
- **Identificação e problema:** *Design and Control of A Tilt-Rotor Tailsitter Aircraft with Pivoting VTOL Capability* — Ma, Smeur, de Croon (TU Delft MAVLab, 2025). Supera a saturação de elevons em descida vertical/transição de *tailsitters* puros e a baixa autoridade de roll em *tilt-rotors* sem elevons.
- **Abordagem técnica:** Combina elevons + rotores inclináveis com controlador em cascata **WLS-INDI** (*Weighted Least Squares* + *Incremental Nonlinear Dynamic Inversion*) e decolagem/pouso pivotado.
- **Métricas / benchmarks:** Ensaios em túnel de vento confirmam melhor controle de roll frente a *tilt-rotor* puro; voos externos autônomos atingem **16 m/s** de cruzeiro com transições completas sem saturação de atuadores.
- **Limitações / pré-requisitos:** Exige atuadores de *tilt* + elevons + controlador INDI dependente de acelerômetros/giroscópios limpos e realimentação rápida de atuador.
- **Aplicabilidade (Módulos A–F):** Módulo B — fundamenta limites de autoridade/saturação em *tailsitters* e diferenciação de arquiteturas VTOL (QuadPlane vs. *tilt-rotor* vs. *tailsitter*).

#### D.9 `arXiv-2603.12791-Kim-Battery-Health-Quadrotors.pdf`
- **Identificação e problema:** *Motion-Specific Battery Health Assessment for Quadrotors Using High-Fidelity Battery Models* — Kim, Park, Kim, Choi, Han (2026). Preenche a lacuna de modelos que tratam bateria apenas como reservatório de energia e ignoram degradação induzida por transientes de corrente.
- **Abordagem técnica:** Módulo embarcado de medição de corrente de faixa ampla baseado em **STM32 Nucleo + SD card** preservando *ripple*/picos/duty-cycle, acoplado a modelo eletroquímico de degradação calibrado por testes RPT e metaheurística para resolver *Loss of Lithium Inventory* (LLI), *Loss of Active Material* (LAM) e crescimento SEI.
- **Métricas / benchmarks:** Demonstra que dois perfis de voo com **mesma energia média consumida** geram trajetórias distintas de degradação (LLI/LAM) em função da estrutura transitória da corrente.
- **Limitações / pré-requisitos:** Requer instrumentação embarcada dedicada, testes laboratoriais de referência (RPT) e solver eletroquímico pesado — incompatível com execução leve em Python *stdlib* puro.
- **Aplicabilidade (Módulos A–F):** Não é requisito direto da Fase 2 (A–F), mas gera **alerta qualitativo útil no Módulo F** (limitar picos/C-rate transitório além da média) e figura nas sugestões opcionais.

#### D.10 `arXiv-2606.19929-Petrlik-Motor-RPM-Preintegration-EKF.pdf`
- **Identificação e problema:** *Motor Angular Speed Preintegration for Multirotor UAV State Estimation* — Petrlík, Novák, Pěnička, Saska (CTU Prague, 2026). Mitiga degradação de estimação de estado quando vibrações das hélices contaminam a IMU em voos ágeis.
- **Abordagem técnica:** Propõe pré-integração de acelerações derivadas da velocidade angular dos motores (**MAS**) como fator em grafo de fatores combinado à odometria LiDAR (**MAS-LO**, sobre GTSAM, open-source).
- **Métricas / benchmarks:** Comparado ao LIO-SAM (inercial), atinge **28%** menor erro absoluto de translação (ATE), **65%** menor erro absoluto de velocidade (AVE) e **14%** menor atraso de medição, com robustez a erros paramétricos.
- **Limitações / pré-requisitos:** Requer telemetria rápida e precisa de RPM de cada motor (ex.: DroneCAN/FOC ou DShot bidirecional) e sofre efeito de distúrbios externos não modelados (vento, efeito solo).
- **Aplicabilidade (Módulos A–F):** Módulo D — reforça a prioridade de rastreamento por RPM real (`INS_HNTCH_MODE=3`, telemetria ESC/DroneCAN) no recomendador de filtros *notch*. Pré-integração MAS completa fica nas sugestões opcionais.

#### D.11 `arXiv-2609.07665-Westcott-Propeller-Wing-eVTOL-Transition.pdf`
- **Identificação e problema:** *Propeller-wing interactions of a lift + cruise eVTOL configuration during transition* — Westcott, Entwistle, Krishna (Univ. Southampton, 2026). Quantifica como posição axial (*upright* vs. *inverted*) e longitudinal dos rotores verticais afeta a asa durante a transição *hover → cruzeiro*.
- **Abordagem técnica:** Túnel de vento em **Re = 52.000–377.000** com tufos, tomadas de pressão e células de carga, modulando ativamente motores dianteiro e traseiro para sustentar altitude e momento de arfagem nulo ao longo da transição.
- **Métricas / benchmarks:** A fase inicial (**razão de avanço $J \in [0, 0.25]$**) é altamente sensível: motor traseiro *upright* em *boom* curto **aumentou $L/D$ em ~+4 unidades**, enquanto motor traseiro *inverted* **reduziu $L/D$ em ~−4 pontos**; configuração `FURU` (*front/rear upright*) em *boom* curto obteve o maior $\Delta C_L/\Delta C_D$ (especialmente $J \in [0.11, 0.25]$).
- **Limitações / pré-requisitos:** Ganhos de `FURU` em *boom* curto vêm de interação com super-vórtices dianteiros que podem aumentar **cargas cíclicas**, exigindo estrutura/atuadores mais pesados e inspeções frequentes; hélices paradas em cruzeiro não foram o foco principal.
- **Aplicabilidade (Módulos A–F):** Módulo B — fundamenta alertas de projeto geométrico de *booms* e orientação de motores em QuadPlanes (*lift+cruise*) durante o cálculo de transição.

#### D.12 `NASA-20230007525-Caprace-Yoon-Quadrotor-Ground-Effect.pdf`
- **Identificação e problema:** *Simulation of a Single Rotor and a Quadrotor Hovering in Full and Partial Ground Effect* — Caprace, Ventura Diaz, Yoon (NASA Ames, 2023). Avalia segurança e desbalanceamento de carga em operações vertiport/borda de telhado (*full* e *partial ground effect* — IGE/IPGE).
- **Abordagem técnica:** Compara CFD de alta fidelidade (`OVERFLOW`, DDES com malha *overset* resolvida na pá) com método de média fidelidade *vortex particle-mesh* (VPM) com *immersed lifting lines* (ILL) e diferentes condições de contorno (no-slip vs. penalização).
- **Métricas / benchmarks:** Boa concordância de cargas ao longo da pá e perfis de *rotorwash* entre VPM e OVERFLOW (salvo pequenas discrepâncias na ponta por BVI); quantifica desbalanceamento de carga em quadricóptero hovering sobre borda de telhado.
- **Limitações / pré-requisitos:** Simulações CFD/VPM pesadas não rodam em CLI leve; discrepâncias na ponta da pá devido à limitação do ILL em capturar surto de BVI.
- **Aplicabilidade (Módulos A–F):** Referência de contexto para alertas de margem de segurança IGE/IPGE (fora do núcleo obrigatório dos Módulos A–F; incluído nas sugestões opcionais).

#### D.13 `NASA-20250010439-Octocopter-Hover-SysID-Multisine.pdf`
- **Identificação e problema:** *System Identification of an Octocopter in Hover using Full-Harmonic Orthogonal Multisine Inputs* — Matt, Altamirano (NASA Langley, 2025/2026). Resolve excitação multieixo simultânea e baixa excitabilidade de yaw em multirrotores redundantes (octocóptero GAMMA).
- **Abordagem técnica:** Firmware **PX4 customizado** injetando sinais *full-harmonic orthogonal multisine* com polaridades invertidas entre manobras repetidas e esquema de alocação de entrada para ampliar resposta de yaw sem correlacionar entradas.
- **Métricas / benchmarks:** **16 manobras *indoor***; esquema de alocação elevou o RMS da taxa de yaw em **+120%** em média. Conclui que, **em condições próximas ao hover**, um modelo com coeficientes constantes individuais $C_T, C_Q$ (desprezando momentos de cubo, giroscópicos de roll/pitch e interação aerodinâmica) prediz com precisão forças, momentos, RPM e potência elétrica.
- **Limitações / pré-requisitos:** Exige firmware PX4 customizado e manobras ativas; conclusão de coeficientes constantes vale **somente em *near-hover* / baixa velocidade** (não cobre regime ágil de 65 km/h do NeuroBEM).
- **Aplicabilidade (Módulos A–F):** Módulos A e D — valida que para *hover* / exportação inicial PX4/Gazebo, coeficientes constantes de empuxo/torque obtidos até de bancada estática são adequados como baseline.

#### D.14 `NASA-TM-20250007320-Shirazi-Multirotor-Wake-CHARM.pdf`
- **Identificação e problema:** *Wake Simulation of the Multirotor Test Bed and Validation of CHARM Software* — Dorsa Shirazi (NASA Ames, jul/2025). Valida o software de vórtices livres CHARM frente a ensaios experimentais de 1, 2, 4 e 6 rotores KDE no túnel subsônico 7×10 pés da NASA Ames.
- **Abordagem técnica:** Simulações com coletivo fixo em túnel de vento e campo livre usando tabelas de aerofólio 2D geradas para o rotor KDE (assumido rígido *hingeless*, `IART=0, HINGE=0, IRIGID=1`).
- **Métricas / benchmarks:** Documenta sistematicamente casos MTB-1R, 2R, 4R e 6R (em túnel vs. campo livre) incluindo arquivos de entrada completos CHARM.
- **Limitações / pré-requisitos:** A própria seção de trabalhos futuros relata: (a) uso de coletivo fixo impede comparação direta de potência sem *trim* para o $C_T$ medido; (b) efeito de parede do túnel; (c) geometria de apenas 1 rotor KDE usada para todos os 6; (d) tabelas de aerofólio disponíveis até Mach 1 sem modos elásticos reais da pá.
- **Aplicabilidade (Módulos A–F):** Módulo A — alerta contra extrapolação cega de modelos de esteira sem *trim* individual de empuxo e sem calibração da geometria real da hélice.

#### D.15 `arXiv-1707.04621-Khawaja-UAV-Air-to-Ground-RF-Channel.pdf`
- **Identificação e problema:** *UAV Air-to-Ground Channel Characterization for mmWave Systems* — Khawaja, Ozdemir, Guvenc (NC State, 2017). Caracteriza canais ar-solo (A2G) para UAVs em diferentes alturas e cenários de propagação.
- **Abordagem técnica:** *Ray tracing* (Remcom Wireless InSite) em **28 GHz e 60 GHz** para 4 ambientes (urbano, suburbano, rural e sobre o mar), analisando RSS e *RMS Delay Spread* (RMS-DS), além de arquitetura de *channel sounder* USRP + GNU Radio.
- **Métricas / benchmarks:** Em altitudes maiores, RSS segue predominantemente o **modelo de dois raios (*two-ray*)**; em cenário urbano, espalhadores altos perturbam o *two-ray* e elevam flutuação (maior em 60 GHz que em 28 GHz); RMS-DS cai com altitude em cenários rural/suburbano.
- **Limitações / pré-requisitos:** Bandas **mmWave (28/60 GHz)** diferem fisicamente das bandas típicas de UAV (915 MHz / 2,4 GHz / 5,8 GHz), limitando transferência direta de coeficientes numéricos — serve para modelo qualitativo de multipercurso/altura.
- **Aplicabilidade (Módulos A–F):** Módulo C — reforça necessidade de incluir margem de *fade*/multipercurso (15–25 dB) além do FSPL ideal (ITU-R P.525) e atenção à altitude/ambiente urbano.

---

### 3.2 Padrões, Application Notes e Manuais em PDF (Grupo C — 9 PDFs)

| Arquivo | Identificação / Escopo | Abordagem, Specs e Métricas Extraídas | Limitações / Pré-requisitos | Módulo(s) |
|---|---|---|---|---|
| `DS-009-Pixhawk-Connector-Standard.pdf` | Pixhawk Connector Standard (12 p.) | Pinagens JST-GH (`TELEM`, GPS+Safety, GPS básico, CAN, I²C, SPI, Power, Debug Full/Mini). **Pull-up I²C 1,5 kΩ** no autopilot; transceptores CAN recomendados `TJA1051TK3/118` ou `LTC2875` com fios trançados; corrente analógica `0–3,3 V` para `0–60 A` (padrão) ou `0–120 A` (high-power). | Texto extraído alerta inconsistência editorial no PDF original ("0–3.3V for 0-50A" ao descrever `VOLTAGE` em vez de `0–50 V`) — conferir tabela gráfica antes de codificar limites fixos. | E |
| `TI-SLVA689-I2C-Pullup-Calculation.pdf` | Texas Instruments SLVA689A (rev. out/2026, 6 p., Rajan Arora) | Equações oficiais $R_{P(\min)} = (V_{CC}-V_{OL(\max)})/I_{OL}$ e $R_{P(\max)} = t_r / (0.8473 \cdot C_b)$; tabela I²C ($V_{OL}$ a 3 mA / 2 mA). Exemplo Fast-mode: **966,67 Ω a 1,77 kΩ**. | Focado em um único par de pull-ups; circuitos multi-placa (FC + GPS + airspeed) exigem cálculo do paralelo equivalente $R_{eq}$. | E |
| `STM32-AN4488-Hardware-Development.pdf` | STMicroelectronics AN4488 Rev 7 (out/2018, 50 p.) | Regras de hardware para **STM32F4xxxx**: $V_{DD}$ 1,8–3,6 V com **100 nF por pino VDD**; `VDDA` com **100 nF + 1 µF** (+ *ferrite bead* opcional); `VREF+` com 100 nF + 1 µF; `VCAP1/VCAP2` conforme regulador interno; `VBAT` 1,65–3,6 V; restrição em `PA0`. | Específico da família **STM32F4**; FCs modernas (FMUv6X/6X-RT) usam STM32H7 ou i.MX RT1176 com requisitos próprios de alimentação/VCAP/FlexSPI. | E |
| `DS-010-Pixhawk-Autopilot-Bus-Standard.pdf` | Pixhawk Autopilot Bus — PAB (19 p.) | Conectores `X1` (básico: `I2C1/2/3` com pull-ups 1,5 kΩ no FMUM, `CAN1/2`) e `X2` (avançado: Ethernet, `SPI6`, `CAN3`). Controle de impedância obrigatório na *baseboard*: **50 Ω single-ended**, **90 Ω diferencial USB**, **100 Ω diferencial Ethernet**. | Diagramas de pinagem são parcialmente gráficos; validar revisão da *baseboard* antes de automatizar auditoria de pinos individuais. | A, D, E |
| `DS-012-Pixhawk-Autopilot-v6X-Standard.pdf` | Pixhawk Autopilot v6X — FMUv6X (21 p.) | Arquitetura modular STM32H7, **até 3 fontes de alimentação redundantes**, **LDO independente por conjunto de sensores**, EEPROM de calibração on-IMU, FRAM (`SPI2`), *secure element* `SE050` (`I2C4`), 2 baterias SMBus ou mais via UAVCAN, revisões de sensores Rev 1–5 (`SPI1/2/3/5`). | Múltiplas revisões de sensores (Rev 1–5) alteram pinagem/modelos de IMU entre lotes. | A, B, D, E, F |
| `DS-014-Pixhawk-Payload-Bus-Standard.pdf` | Pixhawk Payload Bus — PPB (14 p.) | Conector `PPB-40-100W-D`: **12–30 V (25 V nom.), 5 A cont. / 6 A pico**; 100BASE-TX Ethernet (acoplamento capacitivo opcional), CAN/CAN-FD ≥1 Mbit, `5 V/500 mA`, lógica CMOS 3,3 V com **resistores série 220 Ω** e diodos ESD, *hot-swap* via `SENSE_SUPPLY` limitado por **1 MΩ**, trigger/hot-shoe com pull-up ~2,2 kΩ. | Focado em integração de *payloads* (fora da auditoria KiCad mínima de FC, útil como extensão opcional). | B, E |
| `DS-017-Pixhawk-Radio-Interface-Standard.pdf` | Pixhawk Radio Interface — PRI (9 p.) | Conector `PRI-40-100W`: **10–20 V**, 100BASE-T Ethernet + envelope mecânico do módulo de rádio. | Especificação compacta em revisão preliminar (0.1–0.9); foca em rádios IP/Ethernet, não em ELRS/Crossfire UART. | C, E |
| `DS-020-Pixhawk-Autopilot-v6X-RT-Standard.pdf` | Pixhawk Autopilot v6X-RT (30 p.) | Evolução FMUv6X com NXP **i.MX RT1062 / RT1176**, PAB v0.7.0, `SE051` (`I2C3`), FRAM (`FLEXSPI2`), `SPI6`, mesmas regras de LDOs independentes e 3 fontes de alimentação. | Pinagens RT1062/RT1175 diferem substancialmente do STM32H7 (`DS-012`). | D, E |
| `u-blox-ZED-F9P-Integration-Manual-UBX-18010802.pdf` | u-blox ZED-F9P Integration Manual (`UBX-18010802`, **R02**, out/2018, 114 p.) | Operação base/rover **RTCM 3.3** (incl. mensagem 1033 para GLONASS), `UBX-NAV-SVIN`, **`UBX-MON-RF`** (flags de *jamming* broadband e CW em dB acima do normal), proteção ESD RF `PESD0402-140` (0,25 pF), supervisor de antena, *design-in checklist* Seção 8.9. | Revisão **R02 *Advance Information* (2018, firmware HPG 1.00)** — podem existir atualizações em revisões posteriores da u-blox (ex.: R12+). | C, E |

---

### 3.3 Especificações Oficiais Antigravity (Grupo B — 2 arquivos)

| Arquivo | Identificação & Abordagem | Métricas / Regras Críticas Verificadas | Limitações / Pré-requisitos | Módulo(s) |
|---|---|---|---|---|
| `antigravity-hooks-official.md` | Documentação oficial Antigravity Hooks (596 linhas) | Contrato nativo `hooks.json` na raiz do plugin (não `hooks/hooks.json`). Eventos: `SessionStart`, `PreInvocation`, `PostInvocation`, `PreToolUse`, `PostToolUse`, `Stop`. Matchers regex sobre nomes exatos (`edit_file\|write_file`, `run_command`, etc.). `stdin`/`stdout` JSON camelCase (`toolCall`). Timeout padrão `30 s`. | **Fail-open obrigatório:** qualquer erro, saída não-zero, timeout ou JSON inválido em hooks de plugin/usuário **permite a execução da tool**. Gates de segurança **devem** sair com `exit 0` e imprimir `{"decision": "deny", "reason": "..."}`. Em Windows, `cmd.exe` não roda scripts `.sh` (preferir `python3`/`node`). | F |
| `antigravity-build-plugins-official.md` | Documentação oficial Build Plugins (801 linhas) | Schema `plugin.json` (`additionalProperties: false`, `suggestedPrompts` ≤ 3), estrutura de diretórios (`skills/`, `agents/`, `rules/`, `hooks.json`), validação via `agy plugin validate --strict`, suporte a **Agent Plugins 1.1.0** (schema portátil de `hooks.json` com `UserPromptSubmit`). | Plugins instalados residem em diretório *read-only* substituído em updates; caminhos em hooks devem ser relativos ao `<plugin-root>`. | F |

---

### 3.4 Síntese dos Dossiês e Catálogos Internos (Grupo A — 13 arquivos)
- **Dossiês de especificação Fase 2 (`00-INDICE-MESTRE-FONTES.md`, `fontes-catalogo.json`, `Modulo-A`..`Modulo-F`):** consolidam os contratos exatos dos 6 módulos propostos (`uav_export.py`, `fixed-wing-vtol`, `rf-link-budget`, `flight-log-analysis`, `kicad_audit.py`, `hooks.json` + otimizador `S × P`) com 29 URLs oficiais verificadas (`HTTP 200`), incluindo:
  - `Modulo-A`: tabela completa `MulticopterMotorModel` (Gazebo Harmonic), conversão `FRD mm → FLU m`, PX4 `CA_ROTOR*` e ArduPilot `.parm`.
  - `Modulo-B`: polar parabólica, $V_{\text{stall}}$, Carson ($3^{1/4} V_{(L/D)\max} \approx 1,316\times$), $SM = 8\%–12\%$, volumes de cauda $V_{ht}$/$V_{vt}$, parâmetros `VT_*`/`Q_*`.
  - `Modulo-C`: sensibilidades oficiais ExpressLRS (915 MHz: −123 a −111 dBm; 2,4 GHz: −115 a −101 dBm), Crossfire, RFD900x, DJI O3, GNSS (−165 a −167 dBm), ITU-R P.525 FSPL e folga de 60% na 1ª zona de Fresnel.
  - `Modulo-D`: header binário ULog (`0x55 0x4C 0x6F 0x67 0x01 0x12 0x35`, v1, `uint64_t` timestamp), DataFlash `FMT`/`VIBE`/`IMU`/`BAT`/`XKF4`, limiares `VIBE` (15 / 30 m/s²), `INS_HNTCH_MODE` (0–5) e pipeline FFT radix-2 com janela de Hann.
  - `Modulo-E`: gramática S-expression KiCad 6+ (`.kicad_sch` / `.kicad_pcb`), pull-ups cumulativos I²C, IPC-2152, AN4488 e DS-009.
  - `Modulo-F`: regra *fail-closed* de `PreToolUse`, banco inicial de células 21700/18650 (P42A, P45B, P50B, 50S, JP40, VTC6), *derating* térmico (`0 °C`: ~85%, `-20 °C`: ~75–80%) e derivação analítica $\chi^* = m_{\text{bat}}/m_{\text{total}} \approx 1/3$.
- **Dossiês industriais (`artigos-e-industria/00`..`03` e `catalogo-artigos-e-industria.json`, 38 fontes):** consolidam FCs (Pixhawk 6X vs Cube Orange+), propulsão (tabela oficial **T-Motor U8 II Pro KV100 + G27×8.8 @ 48 V**: 12,33 g/W @ 40% até 6,55 g/W @ 100%; Hobbywing XRotor X6/X8/X11 IPX6; KDE XF; Zubax Myxa/Telega FOC), datalinks (Doodle Labs RM-2450, Microhard pMDDL2450 −102,5 dBm, Herelink 1.1, Silvus), células Molicel P45B/P50B e plataformas (Alta X 34,9 kg, M350 RTK 9,2 kg, WingtraOne GEN II 4,8 kg, Trinity Pro 5,75 kg). *Ressalvas preservadas:* site da Quantum-Systems retornou `HTTP 403` em checagem automatizada e URL direta antiga da Molicel P50B retornou `404`.

---

## 4. Matriz Comparativa: Melhorias Propostas × Referências × Conflitos/Divergências

| Melhoria proposta (Contexto) | Referências primárias que a fundamentam | Contribuições técnicas concretas | Conflitos / divergências entre os trabalhos |
|---|---|---|---|
| **Módulo A — Exportador Gazebo SDF, URDF, PX4 `CA_*` e ArduPilot `.parm`** | `Modulo-A`, `arXiv:2106.08015` (NeuroBEM), `arXiv:2308.04326` (Park & Jee), `NASA 20250010439` (Matt), `NASA TM-20250007320` (Shirazi), `DS-010`/`DS-012` | Mapeamento exato `MulticopterMotorModel`, `FRD→FLU`, quaternion `(w,x,y,z)↔(x,y,z,w)`, tensor positivo-definido, `CA_ROTOR*`, `FRAME_CLASS`/`MOT_THST_*`. | **Divergência #1 (Hover vs. Voo Ágil):** `NASA 20250010439` conclui que coeficientes $C_T, C_Q$ constantes (até de teste estático) bastam em *near-hover*, desprezando interação aerodinâmica e momentos de cubo. Já `NeuroBEM` (`2106.08015`) até 65 km/h e `Park & Jee` (`2308.04326`) provam que efeitos não modelados (arrasto, *blade flapping*, flutuação 2/rev e 8/rev) dominam o erro fora do hover. |
| **Módulo B — Asa Fixa e VTOL / QuadPlane** | `Modulo-B`, `arXiv:2301.12316` (Mathur & Atkins), `arXiv:2609.07665` (Westcott), `arXiv:2402.07375` (Chen & Scherer), `arXiv:2503.02158` (Ma et al.) | Polar parabólica, $V_{\text{stall}}$, Carson, $SM$, $V_{ht}/V_{vt}$, energia em 4 fases, parâmetros `VT_ARSP_TRANS`, `Q_ENABLE`, `Q_ASSIST_SPEED`, `Q_TRANS_FAIL`. | **Divergência #2 (Polar ideal vs. Interação na transição):** `Modulo-B` usa polar parabólica idealizada com $C_{D,0}$ fixo. `Mathur & Atkins` (`2301.12316`) mostram *windmilling* negativo (<50% throttle @ 15 m/s) e *pitch-up* forte; `Westcott` (`2609.07665`) mostra que a posição axial do motor traseiro varia $L/D$ em **+4 vs. −4 pontos** em $J \in [0, 0.25]$, além de trade-off com cargas cíclicas estruturais. Além disso, `QuadPlane` (separação vertical/cruzeiro) diverge mecanicamente de `Tilt-Rotor` (`2402.07375`) e `Tailsitter` (`2503.02158`). |
| **Módulo C — RF Link Budget, Fresnel e EMI/GNSS** | `Modulo-C`, `arXiv:1707.04621` (Khawaja), `arXiv:2405.07611` (Spanghero), `DS-017`, `u-blox ZED-F9P` (`UBX-18010802`), `02-Benchmarks` (Doodle Labs, Microhard, Herelink) | FSPL (ITU-R P.525), folga 60% $F_1$, sensibilidades ELRS/Crossfire/RFD900x/DJI O3/pMDDL2450, regras de coexistência e proteção ESD RF (`PESD0402-140`). | **Divergência #3 (FSPL vs. Canal real A2G):** `Modulo-C` adota FSPL + margem empírica `15–25 dB`. `Khawaja` (`1707.04621`) mostra comportamento *two-ray* com perturbação urbana severa em 28/60 GHz (não diretamente recalibrável para 915 MHz / 2,4 GHz / 5,8 GHz). |
| **Módulo D — Análise de Logs ULog / DataFlash / FFT** | `Modulo-D`, `NASA 20250010439` (Matt), `arXiv:2303.14573` (Peringal), `arXiv:2606.19929` (Petrlík), `arXiv:2308.04326` (Park & Jee), `DS-012`/`DS-020` | Header binário ULog, mensagens DataFlash `FMT`/`VIBE`/`IMU`/`BAT`/`XKF4`, limiares 15/30 m/s², FFT radix-2 Hann, `INS_HNTCH_*` / `IMU_GYRO_NF0_*`, regressão `pack_ir`. | **Divergência #4 (Análise passiva vs. SysID ativo / Estimação RPM):** `Modulo-D` propõe diagnóstico passivo offline de logs normais. Já `NASA 20250010439` e `Peringal` (`2303.14573`) exigem excitação ativa dedicada (multisseno ou MRFT) em voo/firmware customizado. E `Petrlík` (`2606.19929`) vai além da filtragem *notch* e substitui a IMU por pré-integração RPM em grafo de fatores. |
| **Módulo E — Auditor Automatizado KiCad S-Expr** | `Modulo-E`, `DS-009`, `DS-010`, `DS-012`, `DS-014`, `DS-017`, `DS-020`, `TI-SLVA689`, `STM32-AN4488`, `u-blox ZED-F9P` | Parser S-expr `.kicad_sch`/`.kicad_pcb`, $R_{P(\min)}/R_{P(\max)}$ cumulativo (`SLVA689`), IPC-2152, desacoplamento `VDDA`, `MountingHole` vs carbono, impedâncias `50/90/100 Ω`, ESD/checklist RF. | **Divergência #5 (Famílias MCU e pull-ups embutidos):** `STM32-AN4488` (Rev 7, 2018) aplica-se a **STM32F4** (`VCAP1/2`, `PA0`), enquanto `DS-012` usa **STM32H7** e `DS-020` usa **i.MX RT1176**. Adicionalmente, `DS-009`/`DS-010` já incluem **1,5 kΩ de pull-up no autopilot**, o que rapidamente viola $R_{P(\min)}$ de `SLVA689` (ex.: 966,7 Ω) se módulos externos duplicarem pull-ups. |
| **Módulo F — Hooks `PreToolUse` e Otimizador de Bateria `S × P`** | `Modulo-F`, `antigravity-hooks-official.md`, `antigravity-build-plugins-official.md`, `arXiv:2109.04741` (Bauersfeld), `arXiv:2603.12791` (Kim), `02-Benchmarks` (Molicel P45B/P50B) | Contrato `hooks.json` na raiz + *fail-closed* (`exit 0` + `deny`), banco real 21700/18650, *derating* térmico e fração $\chi^* \approx 1/3$. | **Divergência #6 (Modelo de bateria e degradação):** `Modulo-F` combina DCIR fixo por célula com regra analítica $\chi^* = 1/3$. `Bauersfeld` (`2109.04741`) mostra necessidade de $R_0(\bar{P}_{\text{cell}}, C_{\text{cell}})$ para atingir 1,3% RMSE em descarga dinâmica. `Kim` (`2603.12791`) mostra que dois perfis com energia igual causam degradação LLI/LAM distinta — não capturada por DCIR nem por `C-rating` médio. *(Também há divergência de portabilidade entre `hooks.json` nativo Antigravity vs. Agent Plugins 1.1.0.)* |
