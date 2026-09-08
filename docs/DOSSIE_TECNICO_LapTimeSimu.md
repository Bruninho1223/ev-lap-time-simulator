# Dossiê Técnico — EV Lap Time Simulator (`LapTimeSimu`)

**Preparado para:** Bruno Marchandeau Cavalcanti Ribeiro
**Objetivo:** dominar o próprio código antes de entrevistas de estágio em motorsport
**Base:** leitura integral do código-fonte + execução real do simulador e da suíte de testes
**Data da análise:** 07/09/2026

> **Regra deste documento:** tudo aqui foi verificado no código ou medido rodando o código.
> Onde algo é ambíguo, está escrito "AMBÍGUO". Onde há bug ou inconsistência física, está
> marcado com ⚠️. Nada foi inventado.

> **NOTA (2026-09-08) — este dossiê precede correções.** Depois desta análise, três itens
> aqui apontados foram corrigidos no código: **B4** (viés de −2,57% no fechamento do momento
> de transferência de carga lateral — agora fecha exatamente, via `Vehicle.sprung_cg_height`
> derivada; autocross transiente 32,466 → 32,492 s), **B1** (canal `f_traction` fixo no eixo
> traseiro — agora soma os eixos motrizes) e **B2** (energia do QSS bruta vs. líquida — agora
> ambos reportam líquida; QSS 0,229 → 0,219 kWh). O **B5** foi revisto e mantido como escolha
> deliberada, com comentário no código. Os números medidos abaixo são os de ANTES das
> correções — a física de fundo e as demais observações continuam válidas. Ver a seção
> "Audit history" do `README.md`.

---

## 0. Sumário executivo — o que você realmente tem

Três modelos coexistem no repositório, e **não são o que você lembrava**. A correção mais
importante deste dossiê:

| # | Modelo | Arquivo | GDL reais | Acoplado ao lap time? |
|---|--------|---------|-----------|----------------------|
| 1 | **QSS massa pontual** | `physics/lap_simulation.py` | 0 GDL dinâmicos (solução algébrica) | Sim — é o solver principal |
| 2 | **Transiente planar + rolagem** | `physics/solver.py` | 4 GDL dinâmicos (long., lat., guinada, rolagem) | Sim — modo `--model transient` |
| 3 | **Vertical 7 GDL / banco 7 postes** | `physics/vertical.py` | 7 GDL (heave, pitch, roll + 4 massas não-suspensas) | **NÃO** — ferramenta separada |

**Você não tem "um modelo de 3 ou 5 GDL e um upgrade para 7 GDL".** Você tem um modelo
planar transiente que o código chama de "3-DOF" (long., lat., guinada) mas que na verdade
integra **4 GDL dinâmicos** porque a rolagem também é um estado dinâmico (φ, φ̇), e um modelo
vertical de 7 GDL **completamente desacoplado**, que só é excitado por um banco de 7 postes
virtual — nunca pela pista durante uma volta.

Se um engenheiro perguntar "seu simulador tem 7 graus de liberdade?", a resposta correta e
honesta é: *"Tenho um plant vertical de 7 GDL implementado e validado, mas ele roda como
banco de 7 postes offline. O solver de volta usa 4 GDL dinâmicos. Acoplar os dois é o
próximo passo, e o gargalo não é o modelo — é que a minha pista não tem perfil de elevação
nem de irregularidades."* Isso soa muito melhor do que uma resposta vaga.

**Números medidos por mim, rodando o código (carro `fse_example`, pista `autocross_fsae`, 573 m):**

| Métrica | QSS | Transiente |
|---|---|---|
| Tempo de volta | 30,667 s | 32,466 s (+5,9 %) |
| Velocidade máx. | 121,6 km/h | 112,1 km/h |
| Aceleração lateral máx. | 2,17 g | 1,87 g |
| Aceleração long. máx. | +0,89 / −2,50 g | +0,81 / −1,76 g |
| Energia | 0,229 kWh (bruta ⚠️) | 0,183 kWh (líquida) |
| Tempo de CPU | ~1 s | ~8 s |

Suíte de testes: **44 passaram, 1 pulado** (`python -m pytest validation -q`, 27 s).
(A documentação diz "40 passed" — desatualizada, ver §11.)

---

## 1. Inventário de arquivos e arquitetura

**2 913 linhas de Python** no pacote `ev_lap_sim` + **827 linhas** de testes = 3 740 linhas.

```
LapTimeSimu/
├── ev_lap_sim/
│   ├── models/                  ← parâmetros (dataclasses frozen, carregadas de JSON)
│   │   ├── vehicle.py    (210)  agregador; Vehicle.from_json(); cargas normais; forças-limite
│   │   ├── tire.py        (78)  mu(Fz) + Magic Formula lateral simplificada
│   │   ├── aero.py        (24)  downforce e arrasto (ClA, CdA constantes)
│   │   ├── powertrain.py (104)  envelope torque×rpm, limite de potência, regen
│   │   ├── battery.py    (120)  OCV(SOC) PCHIP + resistência interna + limites
│   │   ├── suspension.py  (57)  molas + ARB + motion ratio → rigidez de rolagem
│   │   ├── damper.py      (47)  curva força×velocidade em 4 regiões (LS/HS bump/rebound)
│   │   └── track.py      (113)  κ(s); construtor por segmentos
│   ├── physics/
│   │   ├── lap_simulation.py (252)  solver QSS de 3 passagens ← MODELO 1
│   │   ├── solver.py         (461)  solver transiente + modelo de piloto ← MODELO 2
│   │   ├── load_transfer.py  (134)  cargas por canto (elástica/geométrica/não-suspensa)
│   │   ├── vertical.py       (192)  dinâmica vertical 7 GDL / 7-post ← MODELO 3
│   │   └── battery_sim.py     (74)  integração SOC/regen ao longo da volta
│   ├── io/
│   │   ├── track_import.py   (194)  GPX/KML/CSV → κ(s) com Savitzky-Golay
│   │   └── telemetry_export.py(33)  CSV + Parquet
│   ├── tools/
│   │   ├── sweep.py          (175)  varredura de 1-2 parâmetros × lap time
│   │   ├── seven_post.py      (99)  CLI do banco de 7 postes virtual
│   │   └── convert_track_xlsx.py(84) Excel de segmentos → JSON de pista
│   ├── dashboard/app.py      (378)  dashboard Dash/Plotly estilo F1, comparação A/B
│   └── run.py                 (55)  CLI: --model qss|transient
├── validation/               (827)  8 arquivos pytest, 45 testes
├── examples/
│   ├── car_configs/fse_example.json          ← carro FICTÍCIO, declarado no próprio JSON
│   └── track_configs/                        skidpad, autocross (573 m),
│                                             ENDURANCE GERMANY.xlsx → endurance_germany.json,
│                                             autocross_example.gpx
├── output/                   (telemetria gerada, HTMLs, planilha de parâmetros VD)
├── README.md (14 kB), USER_GUIDE.md (9 kB)
└── 01_chassissim_parametros_e_engenharia.md  ← documento de projeto/pesquisa (em PT-BR)
```

**Padrão arquitetural:** separação limpa entre *parâmetros* (`models/`, dataclasses imutáveis),
*física* (`physics/`, funções puras que recebem `Vehicle` + estado), *E/S* (`io/`) e
*aplicações* (`tools/`, `dashboard/`, `run.py`). É uma arquitetura defensável em entrevista:
a imutabilidade dos dataclasses (`frozen=True`) permite `dataclasses.replace()` para varreduras
de setup sem efeitos colaterais — e existe um teste que verifica exatamente isso
(`test_set_nested_param`: o veículo original não é alterado).

### ⚠️ Versionamento: NÃO existe repositório git

Há um `.gitignore` bem escrito (`__pycache__/`, `*.pyc`, `.pytest_cache/`, `output/`,
`*.egg-info/`, `build/`, `dist/`) mas **nenhum diretório `.git`**. O projeto nunca foi
inicializado sob controle de versão.

**Ação recomendada antes de qualquer entrevista:** `git init`, um commit inicial, e subir num
GitHub privado ou público. Recrutadores de motorsport pedem link de repositório com muita
frequência, e "tenho o código mas não está versionado" é uma resposta ruim para uma vaga de
engenharia de simulação, onde controle de versão é higiene básica.

---

## 2. Os três modelos, grau a grau de liberdade

### 2.1 Modelo 1 — QSS massa pontual (`lap_simulation.py`)

**Graus de liberdade dinâmicos: zero.** Não há equação diferencial de movimento do corpo.
O carro é um ponto de massa `m` e o problema é *algébrico*: em cada ponto da pista,
"qual a maior velocidade compatível com o atrito disponível?".

O que existe fisicamente:
- Equilíbrio de forças no plano (não há inércia de guinada, rolagem ou arfagem).
- Carga normal total = `m·g + downforce(v)`, dividida **igualmente pelos 4 pneus** (`vehicle.max_lat_force`: `mu_lat(Fz/4)·Fz`).
- **Zero transferência de carga** — nem lateral, nem longitudinal. É a hipótese central e a maior fonte de otimismo do modelo.
- Acoplamento combinado por **elipse de atrito** (`_ellipse_fraction`).

### 2.2 Modelo 2 — Transiente planar + rolagem (`solver.py`)

O docstring diz "3-DOF bicycle model". Contagem honesta do vetor de estados (9 estados):

| Estado | Símbolo | Natureza | É GDL dinâmico? |
|---|---|---|---|
| `s` | distância na linha central [m] | cinemático (Frenet) | não |
| `n` | desvio lateral da linha central [m] | cinemático (Frenet) | não |
| `epsi` | erro de rumo vs. tangente da pista [rad] | cinemático (Frenet) | não |
| `vx` | velocidade longitudinal no referencial do chassi [m/s] | **dinâmico** | **sim (1)** |
| `vy` | velocidade lateral no referencial do chassi [m/s] | **dinâmico** | **sim (2)** |
| `r` | taxa de guinada [rad/s] | **dinâmico** | **sim (3)** |
| `phi` | ângulo de rolagem [rad] | **dinâmico** | **sim (4)** |
| `phi_dot` | taxa de rolagem [rad/s] | derivada de φ | (parte do GDL 4) |
| `dfz_long` | transferência longitudinal de carga [N] | estado de atraso de 1ª ordem | não é GDL |

**Significado físico de cada GDL:**

1. **Longitudinal (vx)** — captura aceleração e frenagem reais: quanto de força o pneu do
   eixo motriz consegue transmitir *dado o Fz instantâneo daquele eixo*, limitado pelo
   envelope do motor e pela potência elétrica disponível. É o que dá o "surge" da saída de curva.
2. **Lateral (vy)** — dá origem ao **ângulo de deriva do carro (body slip angle)** e, junto com `r`,
   aos ângulos de escorregamento dos eixos: `α_f = atan2(vy + a·r, vx) − δ`, `α_r = atan2(vy − b·r, vx)`.
   Sem `vy` não existe conceito de sub/sobre-esterço no modelo.
3. **Guinada (r), com inércia `Izz`** — é o que faz o carro *demorar* para girar. `Izz` é o
   parâmetro que separa "o carro muda de direção instantaneamente" (QSS) de "o carro tem
   inércia rotacional e a resposta em guinada tem constante de tempo". Equação:
   `Izz·ṙ = a·Fy_f − b·Fy_r` (sem momento alinhante, sem torque vectoring longitudinal).
4. **Rolagem (φ, φ̇), com inércia `Ixx`** — massa suspensa girando em torno do eixo de rolagem:
   `Ixx·φ̈ = m_s·a_y·h_arm − K_φ·φ − C_φ·φ̇`, onde `h_arm = h_cg − h_eixo_rolagem`.
   É um oscilador de 2ª ordem: a transferência de carga elástica **não é instantânea**, ela
   segue a dinâmica da rolagem. Isso é exatamente o que o modelo QSS não tem.

**O que NÃO é GDL no modelo de volta:**
- **Arfagem (pitch)**: não existe como GDL. Substituída por um **atraso de 1ª ordem** com
  constante `tau_pitch = 0,08 s` aplicado ao valor de regime `m·a_x·h_cg/L`. `Iyy` existe no JSON
  mas **só é usado pelo modelo vertical de 7 GDL**, nunca pelo solver de volta.
- **Heave (elevação vertical)**: não existe no solver de volta.
- **Rotação das rodas**: não há GDL de velocidade angular de roda. Não há slip ratio, não há
  controle de tração real, não há bloqueio de roda em frenagem, não há diferencial.

### 2.3 Modelo 3 — Vertical 7 GDL (`vertical.py`) — **desacoplado**

14 estados = 7 GDL × (posição + velocidade):

| GDL | Significado físico |
|---|---|
| `z_s` | heave da massa suspensa [m] (positivo para cima) |
| `theta` | arfagem [rad] (positivo = nariz para cima), inércia `Iyy` |
| `phi` | rolagem [rad], inércia `Ixx` |
| `z_u,fl/fr/rl/rr` | deslocamento vertical das 4 massas não-suspensas |

Modelo de canto: mola (wheel rate = `k_mola·MR²`) + amortecedor não-linear de 4 regiões entre
chassi e roda; pneu como mola vertical (`k_t`, padrão 100 000 N/m) entre roda e o "poste".
Coordenadas de **desvio** em torno do equilíbrio estático — a gravidade se cancela e as cargas
estáticas são somadas depois (`f_contact = fz_static + k_t·(z_road − z_u)`).

**Verificado por grep: nenhum módulo do solver de volta importa `vertical.py`.** Os únicos
consumidores são `tools/seven_post.py` e `validation/test_vertical.py`. A única ponte entre o
modelo vertical e o de volta é indireta: se `damper_front`/`damper_rear` existirem no JSON,
`load_transfer.roll_damping_split()` usa os coeficientes LS reais (`c_ls_médio·MR²·t²/2`) em vez
do `zeta_roll` paramétrico.

Saídas do banco de 7 postes: **transmissibilidade de heave** (amplitude corpo / amplitude pista),
**CPL** (contact patch load variation — desvio-padrão relativo da força de contato; menos variação
= mais aderência disponível) e **histograma de velocidade de amortecedor**.

Para o carro exemplo: frequência natural de heave calculada = √(84 375 / 258) / 2π ≈ **2,88 Hz**
(rigidez total nas 4 rodas 84 375 N/m, massa suspensa 258 kg) — coerente com a faixa 2,5–3,5 Hz
típica de FSAE.

---

## 3. Modelo de pneu

### 3.1 O que está implementado

**Camada 1 — coeficiente de atrito com sensibilidade de carga (linear):**

```
mu(Fz) = mu_nom · (1 − sens · (Fz − Fz_ref)/Fz_ref),   saturado em mu ≥ 0,2·mu_nom
```

`Fz` é a carga **por pneu**. Existem `mu_lat_nom` e `mu_long_nom` separados (1,60 e 1,50 no
carro exemplo), com a mesma `load_sensitivity` (0,08) e `Fz_ref` = 750 N.

**Camada 2 — força lateral pura, Magic Formula (Pacejka) simplificada:**

```
Fy = −D · sin( C · atan( B·α − E·(B·α − atan(B·α)) ) ),   com D = mu_lat(Fz)·Fz
```

Padrões: `B = 16`, `C = 1,5`, `E = 0,6`. Consequências que eu calculei rodando o código:
- **Pico de força lateral em α ≈ 6,20°** (`alpha_peak = tan(π/2C)/B`, aproximação com E=0).
- **Rigidez de curva (cornering stiffness) = B·C·D** — a inclinação exata da MF na origem.
  Como D escala com `mu(Fz)·Fz`, a rigidez de curva herda a sensibilidade de carga.

**Camada 3 — combinado: elipse de atrito, não Magic Formula combinada.**
No QSS: `frac = √(1 − (Fy_req/Fy_max)²)` multiplica a capacidade longitudinal.
No transiente: `Fy = Fy_puro · √(1 − (Fx/cap_x)²)` por eixo.

**Rigidez vertical do pneu** (`vertical_stiffness`, padrão 100 kN/m): usada **exclusivamente**
pelo modelo de 7 postes.

### 3.2 O que NÃO está implementado — seja explícito sobre isto

| Ausente | Consequência prática |
|---|---|
| **Slip ratio / curva Fx(κ)** | Fx é *comandado* e apenas saturado em `mu_long·Fz`. Não há dinâmica de patinação, nem travamento de roda, nem controle de tração baseado em escorregamento longitudinal. |
| **Magic Formula combinada (fatores G)** | O acoplamento é a elipse geométrica, que é uma aproximação: assume que a fronteira combinada é uma elipse perfeita e que a redução de Fy é isotrópica. Pneus reais têm fronteira assimétrica. |
| **Comprimento de relaxação (relaxation length)** | **Crítico para a pergunta de "transiente de mudança rápida de direção".** A força lateral aparece *instantaneamente* com o ângulo de escorregamento. Em pneu real ela leva ~0,2–0,5 m de rolamento para se estabelecer. Num slalom rápido, o modelo prevê a resposta lateral mais rápida do que a realidade. |
| **Momento alinhante `Mz`** | Não há realimentação de esterçamento nem trail; o modelo de piloto é puramente cinemático/de erro. |
| **Câmber (γ) e convergência (toe)** | Sem efeito de câmber na força lateral, apesar de o documento de projeto (`01_chassissim...`) listar curva de ganho de câmber como parâmetro desejado. |
| **Pressão e temperatura** | Sem sensibilidade térmica ou de pressão, portanto sem degradação ao longo do stint. |
| **Sh / Sv (offsets)** | Curva perfeitamente simétrica e passando pela origem. |
| **Ajuste a dados TTC** | B, C, E são **valores padrão "típicos de slick FSAE"** escritos à mão no código — não foram ajustados a nenhum dado do Tire Test Consortium. Isto está honestamente documentado no próprio docstring: *"replace them with values fitted to TTC data when available"*. |

### 3.3 Justificativa de engenharia (o que responder)

> **"Por que Magic Formula simplificada e não uma MF completa de 20+ coeficientes?"**
>
> Porque eu não tenho os dados para justificar os coeficientes. Uma MF completa com Sh, Sv,
> câmber, pressão e combinado tem dezenas de parâmetros que só fazem sentido se ajustados a
> dados de bancada — TTC ou equivalente. Ajustar 20 parâmetros a zero dado é acrescentar
> incerteza disfarçada de precisão. O que eu implementei captura os três efeitos que dominam
> o tempo de volta: (1) o pico de aderência, (2) a **sensibilidade de carga**, que é o que faz
> a transferência de carga custar tempo, e (3) a saturação suave após o pico, que é o que
> permite ao modelo de piloto perceber que o eixo traseiro está escorregando. A estrutura
> B/C/E está lá e é o ponto de entrada direto para dados TTC — trocar os três números e a
> curva passa a ser a do pneu real, sem mudar nenhuma outra linha de código.

> **"Por que elipse de atrito e não combinado real?"**
>
> Elipse é a hipótese padrão em simulação QSS e é consistente com o nível de fidelidade do
> resto do modelo. Ela erra na fronteira (pneus reais não são elípticos, e a degradação de Fy
> com Fx depende da carga), mas o erro é de segunda ordem comparado a não ter transferência de
> carga, que é de primeira ordem. Fiz a escolha na ordem certa: primeiro o efeito grande.

---

## 4. Quasi-steady-state vs. transiente — o que é capturado e o que não é

O projeto tem **os dois**, e a comparação entre eles é o argumento de venda do projeto.

### 4.1 QSS (`--model qss`)

**É quasi-steady-state no sentido estrito:** em cada ponto da trajetória, o carro é assumido
em equilíbrio instantâneo. A única "dinâmica" é a integração de v²(s) ao longo da distância,
que é uma consequência cinemática, não uma equação de movimento.

**Captura:**
- Limite de curva em regime (aderência lateral vs. `m·v²·κ`).
- Efeito da velocidade na aderência via downforce (loop de ponto fixo, porque Fy_max depende de v).
- Envelope de tração: torque×rpm, limite elétrico de 80 kW, limite de rpm.
- Frenagem limitada por aderência e por capacidade hidráulica.
- Arrasto aerodinâmico e resistência ao rolamento.
- Elipse de atrito (uso combinado).
- Restrição de tração ao(s) eixo(s) motriz(es) via `drive_type` (rwd/fwd/awd).

**NÃO captura:**
- Transferência de carga lateral e longitudinal (nenhuma).
- Inércia de guinada — o carro "gira" instantaneamente.
- Ângulos de escorregamento, sub/sobre-esterço, balanço de setup.
- Efeito de molas, ARBs, amortecedores, centros de rolagem — **verificado numericamente:**
  varrer `arb_front` de 0 a 16 000 Nm/rad no QSS dá **exatamente 30,667 s nos dois casos**.
- Fases de transição: frenagem → entrada → ápice → saída. O QSS assume que a transição entre
  o limite lateral e o limite longitudinal é instantânea e perfeita.
- Mudanças rápidas de direção (slalom, chicane): sem inércia de guinada e sem `vy`, o modelo
  trata cada ponto de forma independente. Um slalom é tratado como uma sequência de curvas
  em regime, o que é fisicamente falso.
- Trajetória: o QSS segue a linha central, não há racing line.

### 4.2 Transiente (`--model transient`)

**Não é um QSS "melhorado" — é integração no tempo de equações de movimento.**

**Captura adicionalmente:**
- Transferência de carga lateral **dinâmica**, seguindo a dinâmica de 2ª ordem da rolagem.
- Transferência de carga longitudinal com atraso de 1ª ordem (τ = 0,08 s).
- Inércia de guinada (`Izz`) — resposta de guinada com constante de tempo real.
- Ângulo de deriva do carro e ângulos de escorregamento por eixo.
- **Balanço de setup**: distribuição de rigidez de rolagem F/R muda qual eixo satura primeiro.
  **Verificado numericamente:** varredura de `arb_front` no transiente → 32,603 s (0 Nm/rad),
  **32,466 s (8 000)**, 32,529 s (16 000). Existe um ótimo real e a sensibilidade é de ~0,14 s
  na volta. **Este é o número que prova que o modelo transiente tem valor de engenharia.**
- Fases de transição e o custo de tempo delas.
- Realimentação da bateria: SOC baixo → menos potência disponível → carro mais lento.

**Ainda NÃO captura:**
- **Comprimento de relaxação do pneu** — a força lateral responde instantaneamente ao ângulo
  de escorregamento. É a limitação mais relevante justamente na pergunta "mudança rápida de
  direção": o modelo tem a inércia de guinada certa mas a construção de força no pneu é
  instantânea, então ele é otimista em manobras de alta frequência (slalom FSAE, chicane).
- Arfagem como GDL, heave, irregularidades da pista.
- Dinâmica de roda / slip ratio / diferencial / torque vectoring por roda.
- Racing line: **o piloto persegue a linha central**, com desvio máximo medido de 0,71 m
  no autocross. Um piloto real corta o ápice. Isto sozinho vale segundos.
- Elevação, banking, atrito variável, vento.

### 4.3 A diferença medida — e o que ela significa

QSS 30,667 s → transiente 32,466 s = **+5,9 %** no autocross; no skidpad, 4,606 s → 4,942 s
(+7,3 %). O README afirma "tipicamente 3–8 % mais lento" — confirmado.

**Esses ~6 % são exatamente o custo da transferência de carga + sensibilidade de carga + fases
de transição.** É uma frase que se defende bem numa entrevista, porque é o resultado de um
experimento controlado dentro do seu próprio código: mesmo carro, mesma pista, mesmo pneu,
mesmo envelope de powertrain — só muda a física do chassi.

---

## 5. Transferência de carga

### 5.1 Lateral — decomposição em 3 termos (`load_transfer.py`)

Por eixo, dFz = metade da diferença externo−interno:

```
dFz = (K_φ·φ + C_φ·φ̇)/t          ← ELÁSTICA  (via molas + ARB, segue a dinâmica de rolagem)
    + m_s,eixo·a_y·z_rc/t          ← GEOMÉTRICA (via centro de rolagem, instantânea)
    + m_u,eixo·a_y·r_pneu/t        ← NÃO-SUSPENSA (CG da massa não-suspensa na altura do cubo)
```

Esta é a decomposição padrão da literatura (Milliken/Gillespie) e é a coisa mais "de engenheiro
de dinâmica veicular" no seu código. Vale saber recitá-la.

- **Elástica**: passa pelas molas/ARB → é a parte que o setup controla e a parte que *atrasa*,
  porque φ é um estado dinâmico de 2ª ordem.
- **Geométrica**: transmitida diretamente pelos braços através do centro de rolagem → é
  instantânea, não passa pela mola. Altura de RC alta = mais transferência instantânea.
- **Não-suspensa**: a massa não-suspensa não rola com o chassi; seu CG está na altura do cubo.

Rigidez de rolagem por eixo: `K_φ = wheel_rate·t²/2 + ARB`, com `wheel_rate = k_mola·MR²`.
Amortecimento de rolagem: se houver amortecedores definidos, usa os coeficientes LS reais
(`c_ls_médio·MR²·t²/2`); senão, paramétrico `C = 2·ζ·√(K_φ·Ixx)` com ζ = 0,7.

**Para o carro exemplo eu calculei:**
- `K_φ` total = 41 313 Nm/rad
- Distribuição de rigidez de rolagem dianteira = **53,7 %** vs. distribuição de peso dianteira
  de **47 %** → setup deliberadamente **subesterçante** (o dianteiro absorve mais transferência
  do que sua parcela de peso). Boa munição de entrevista: você sabe *por que* o carro exemplo
  é subesterçante.
- Gradiente de rolagem = **0,82 °/g** (faixa típica FSAE 0,5–1,5 °/g ✓).

### ⚠️ 5.2 Erro sistemático de −2,57 % no fechamento do momento

Rodei o balanço de momentos: `dFz_f·t_f + dFz_r·t_r` deveria valer `m·a_y·h_cg`. Medido:

| a_y | Modelo | Exato | Erro |
|---|---|---|---|
| 0,5 g | 401,3 Nm | 411,9 Nm | −2,57 % |
| 1,0 g | 802,6 Nm | 823,8 Nm | −2,57 % |
| 1,5 g | 1 203,9 Nm | 1 235,6 Nm | −2,57 % |
| 2,0 g | 1 605,2 Nm | 1 647,5 Nm | −2,57 % |

O erro é **perfeitamente proporcional** (mesma % em todo a_y), o que identifica a causa: é um
erro de *altura*, não de dinâmica. O modelo usa a **altura do CG total** (`cg_height` = 0,28 m)
como braço da massa suspensa, quando o correto seria a altura do CG **da massa suspensa**.
Com m_s = 258 kg, m_u = 42 kg e h_u = raio do pneu = 0,2286 m, a consistência exigiria
h_s = (300·0,28 − 42·0,2286)/258 = **0,2884 m**, não 0,28 m.

**Consequência física:** o modelo **subestima** a transferência de carga lateral em ~2,6 %, o
que o torna levemente **otimista** em aderência. O teste `test_lateral_transfer_steady_state`
aceita 10 % de erro, então ele passa e o problema fica escondido.

**Não corrija sem pensar** — a correção é trocar `vehicle.cg_height` por uma `sprung_cg_height`
derivada, mas isso muda `_steady_state_roll`, `_derivatives` e os tempos de volta de referência.
Trate como item de backlog consciente, não como bug urgente. **Se um entrevistador te perguntar
sobre validação, mencionar que você conhece um viés sistemático de −2,6 % no seu próprio modelo
é um sinal muito forte de maturidade.**

### 5.3 Longitudinal

```
dfz_long_target = ΣFx_pneus · h_cg / L
d(dfz_long)/dt  = (dfz_long_target − dfz_long) / tau_pitch,    tau_pitch = 0,08 s
```

Um filtro passa-baixa de 1ª ordem substituindo um GDL de arfagem. É uma aproximação
defensável: a resposta de arfagem de um carro de corrida é dominada pelo amortecimento
(sobreamortecida ou próximo do crítico), então um atraso de 1ª ordem captura a constante de
tempo sem introduzir uma ressonância de arfagem espúria — que seria pior do que não ter, se
`Iyy` e o amortecimento não forem bem conhecidos.

**No QSS não há transferência longitudinal nenhuma.** O código admite isso explicitamente em
`Vehicle.max_traction_force`: usa a parcela estática + aero do eixo motriz, "sem transferência
longitudinal de peso". Para um RWD acelerando, isso **subestima** a tração (a transferência
carregaria o traseiro). Combinado com a ausência de transferência lateral (que superestima),
os dois erros do QSS vão em direções opostas e não se cancelam de forma controlada.

---

## 6. Aerodinâmica

```python
downforce(v) = 0,5 · ρ · ClA · v²        # ClA já inclui a área (m²)
drag(v)      = 0,5 · ρ · CdA · v²
ρ = 1,225 kg/m³ (fixo, nível do mar)
```

Carro exemplo: ClA = 3,0 m², CdA = 1,2 m², `aero_balance_front` = 0,45.

**Distribuição:** `aero_balance_front` é uma **constante**. No QSS ela só entra em
`driven_load_fraction` (qual fração da carga o eixo motriz carrega). No transiente ela divide
a downforce entre os eixos em `axle_static_loads`. Não há aeromap.

**Limitações e como justificá-las:**

| Ausente | Por que importa | Justificativa da escolha |
|---|---|---|
| Mapa aero vs. ride height | Em carro com efeito solo, ClA varia fortemente com altura e arfagem | Sem GDL de heave/pitch no solver de volta, um aeromap não teria entrada para consumir. Coerente com o nível do modelo. |
| Deriva do balanço aero com velocidade | Balanço real migra com velocidade e ângulo de guinada | Requer dados de CFD/túnel que o projeto não tem |
| Sensibilidade a ângulo de guinada (yaw) | Perda de downforce em deriva | Idem |
| Momento de arfagem do arrasto | Arrasto aplicado no CG, sem braço | Efeito de 2ª ordem em FSAE (velocidades baixas) |
| ρ variável (altitude/temperatura) | Frankfurt vs. Nevers muda ~3 % | Trivial de adicionar; ainda não foi |

Como você foi **chefe do departamento de Aerodinâmica** na Formula Student, esta é a seção onde
você vai ser mais cutucado. A resposta forte é: *"o modelo aero é deliberadamente o mais simples
possível — ClA e CdA constantes — porque o solver de volta não tem os GDL verticais que
alimentariam um aeromap. Adicionar um mapa de ride height sem ter heave e pitch como estados
seria fisicamente incoerente. A sequência correta de desenvolvimento é: primeiro acoplar o
modelo vertical de 7 GDL que já tenho ao solver de volta, e só então o aeromap tem sentido."*

Existe um teste que verifica o efeito aero corretamente
(`test_downforce_increases_cornering_speed`: com ClA=3,5 o carro é mais rápido num círculo de
25 m do que sem aero).

---

## 7. Diagrama g-g e envelope de performance

**Seja preciso aqui, porque é fácil exagerar.**

- **NÃO existe um gerador de envelope g-g.** Não há função que varra a_y e devolva o a_x máximo
  disponível, nem uma tabela g-g-v pré-computada (que é como o ChassisSim e a maioria das
  ferramentas comerciais funcionam).
- **O que existe** é a *elipse de atrito aplicada ponto a ponto*:
  - QSS: `_ellipse_fraction(v, κ) = √(1 − (Fy_req/Fy_max)²)` multiplicando a força longitudinal.
  - Transiente: `ellipse_scale(Fx, cap_x) = √(1 − (Fx/cap_x)²)` multiplicando Fy, **por eixo**.
- **O "G-G DIAGRAM" do dashboard** (`make_gg_fig`) é um **scatter de a_x vs. a_y realizados**
  ao longo da volta, não um envelope teórico. É um gráfico de *uso* de aderência: a borda da
  nuvem é o limite atingido; os buracos são aderência não usada.

Formulação correta em entrevista: *"eu não pré-computo uma superfície g-g; eu aplico a restrição
de elipse de atrito localmente em cada ponto e ploto o g-g realizado como diagnóstico. A
diferença é que o ChassisSim gera o envelope como tabela e interpola — o que é mais rápido para
otimização, mas exige que o envelope seja independente do estado. Aplicar localmente me deixa
depender do estado (carga por canto no transiente), que é justamente o efeito que eu queria
capturar."*

Existe teste verificando que o uso combinado nunca sai da elipse (`test_friction_ellipse`,
tolerância 5 %).

---

## 8. Método numérico

### 8.1 QSS — algoritmo clássico de 3 passagens no domínio da distância

Malha uniforme em `s` com passo `ds` (0,5 m no autocross, 0,25 m no skidpad).

**Passagem 1 — limite de curva.** Para cada ponto: qual v satisfaz `m·v²·|κ| = Fy_max(v)`?
Não tem solução fechada porque Fy_max depende de v (downforce → carga → sensibilidade de carga).
Resolvido por **ponto fixo com relaxação de 0,5**:
```
v_novo = √( Fy_max(v_it) / (m·κ) );  v_it ← 0,5·(v_it + v_novo)
```
Máximo 50 iterações, tolerância 1e-4 m/s. A relaxação de 0,5 é o que garante convergência —
sem ela a iteração pode oscilar, porque a downforce cria realimentação positiva (mais rápido →
mais carga → mais aderência → mais rápido).

**Passagem 2 — aceleração (forward).** Integra para frente:
```
v²(i+1) = v²(i) + 2·(F_líq/m)·ds,    F_líq = min(F_aderência·frac_elipse, F_powertrain) − F_resistiva
```
Essa forma é **exata** para força constante no intervalo `ds` (é o teorema trabalho-energia,
não uma expansão de Taylor) — por isso o erro de discretização é pequeno.

**Passagem 3 — frenagem (backward).** Mesma integração para trás, com
`F = min(F_aderência·frac_elipse, F_freio) + F_resistiva`.

**Perfil final = mínimo ponto a ponto** das três.

**Tratamento dos ápices.** Não há detecção explícita de ápices. As passagens começam no
**mínimo global** de `v_lim` (`start = argmin(v_lim)`) — que é garantidamente um ápice — e o
mínimo ponto a ponto resolve todos os outros ápices implicitamente: cada ápice local é um ponto
onde `v_lim` é menor que o que forward e backward conseguem alcançar, então ele "vence" o
mínimo e vira condição inicial das duas passagens que passam por ali. É elegante e é o padrão
da literatura.

**Convergência (periodicidade em pista fechada).** As passagens dão **duas voltas** (`steps = 2n`)
para que a condição inicial no ponto de partida seja periódica — sem isso, o primeiro ponto
teria a velocidade do limite de curva em vez da velocidade que o carro realmente traz do trecho
anterior. Em pista aberta, `v[0] = 0,5 m/s` (largada parada) e uma passagem só.

**Convergência de malha — medida por mim (autocross, carro exemplo):**

| ds [m] | n pontos | Tempo de volta |
|---|---|---|
| 1,00 | 574 | 30,7310 s |
| 0,50 | 1 147 | 30,6670 s |
| 0,25 | 2 293 | 30,6302 s |
| 0,10 | 5 732 | 30,6088 s |

Variação total de ds=1,0 → ds=0,1: **0,40 %**, monotônica e claramente convergindo. Existe um
teste automatizado (`test_integration_step_convergence`, exige < 1 % entre ds=1,0 e ds=0,25).
**Este é um número que você deve saber de cor** — "eu verifiquei convergência de malha" é a
diferença entre um simulador e um script.

### 8.2 Transiente — RK4 de passo fixo no domínio do tempo

- **RK4 explícito, passo fixo, dt = 1 ms** por padrão.
- **Comandos congelados durante o passo** (zero-order hold): δ, Fx_tração e Fx_freio são
  calculados uma vez no início do passo e mantidos nos 4 estágios do RK4.
- Log decimado a cada 10 passos → **telemetria a 100 Hz**.
- Cruzamento da linha de chegada detectado por `s ≥ comprimento`, com **interpolação linear**
  do instante exato dentro do passo — importante para não quantizar o tempo de volta em 1 ms.
- Guarda: `max_time = 300 s`; se não completar, levanta `RuntimeError` sugerindo checar os
  ganhos do piloto.

**Por que RK4 de passo fixo e não `scipy.solve_ivp`?** O docstring responde e a resposta é boa:
*as entradas do piloto são descontínuas* (troca acelerador/freio). Um integrador adaptativo
com controle de erro reduz o passo drasticamente em cada descontinuidade, o que custa tempo e
não melhora a precisão física — porque a descontinuidade é real, não numérica. Passo fixo dá
custo determinístico e robustez. **É a resposta certa e é exatamente o tipo de decisão que um
engenheiro de performance quer ouvir justificada.**

**Convergência temporal — medida por mim:**

| dt | Tempo de volta |
|---|---|
| 2,0 ms | 32,4661 s |
| 1,0 ms | 32,4664 s |
| 0,5 ms | 32,4656 s |

Variação de **0,8 ms** ao quadruplicar a resolução (0,0025 %). O passo de 1 ms está muito
folgado — poderia rodar a 2 ms e ganhar 2× de velocidade sem perda mensurável. (Isso mudaria
se o modelo vertical fosse acoplado: wheel hop a ~12–15 Hz exigiria dt ≤ 0,5 ms.)

### 8.3 Coordenadas de Frenet e o modelo de piloto

O estado de posição é curvilíneo em relação à linha central:
```
ṡ    = (vx·cos(εψ) − vy·sin(εψ)) / (1 − n·κ)      [denominador saturado em 0,2]
ṅ    = vx·sin(εψ) + vy·cos(εψ)
ε̇ψ   = r − κ·ṡ
```

**Piloto — esterçamento:**
```
δ_cmd = L·κ_lookahead                    ← feedforward Ackermann
      + (Fy_f_req/C_f − Fy_r_req/C_r)    ← termo de escorregamento (sub/sobre-esterço)
      − k_n·n − k_εψ·εψ                  ← realimentação de trajetória
      − k_yaw·(r − κ·vx)                 ← amortecimento de guinada
```
com lookahead de 0,20 s, saturação em `max_steer_deg` e **limite de taxa de 4 rad/s** (um piloto
não dá degrau de volante).

**Piloto — pedais:** persegue o perfil QSS *ciente de transferência de carga* (§8.4) com margem
de **0,96**, via `a_req = (v_alvo_à_frente² − vx²)/(2·lookahead) + k_speed·(v_alvo_aqui − vx)`.
Há um "controle de tração" rudimentar: se `|α_r| > α_pico`, reduz o pedido de tração
proporcionalmente ao excesso.

**⚠️ Observação medida:** no autocross, `|α_r|` chega a **11,14°** contra um α_pico de 6,20°.
O TC não impede a saturação do eixo traseiro — o modelo está simulando excursões reais de
sobre-esterço. Isso não é necessariamente errado (piloto real também erra), mas significa que o
tempo de volta transiente inclui pilotagem **não ótima**. É um ponto honesto a levantar: o
tempo transiente é "tempo do meu piloto virtual", não "tempo mínimo teórico". Um solver de
tempo mínimo (optimal control) daria outro número.

### 8.4 Perfil-alvo com limite de curva ciente dos eixos

`_corner_speed_limit_axle_aware` é uma peça inteligente do código e vale destacá-la. Em vez do
limite de massa pontual, ela resolve por ponto fixo (40 iterações):

```
para v candidato:  a_y = v²κ  →  φ_regime  →  cargas nos 4 cantos
                   cap_f = Fy_max(fl) + Fy_max(fr);  cap_r = Fy_max(rl) + Fy_max(rr)
                   demanda: eixo dianteiro = m·a_y·b/L ; traseiro = m·a_y·a/L
                   cap = min(cap_f/(b/L), cap_r/(a/L))     ← o PRIMEIRO eixo a saturar manda
```

É isto que codifica **balanço (sub/sobre-esterço)** no alvo: o eixo com menos capacidade
*relativa à sua demanda* limita a velocidade. Sem isso, o piloto virtual entraria rápido demais
e rodaria — o comentário no código diz exatamente isso.

---

## 9. Bibliotecas, estruturas de dados e ferramentas

**Dependências declaradas** (`pyproject.toml` / `requirements.txt`), Python ≥ 3.11:

| Lib | Versão mín. | Onde é usada, concretamente |
|---|---|---|
| **NumPy** | 1.26 | Vetorização de toda a malha da pista, `interp`, `gradient`, `clip`, `trapezoid`, álgebra do RK4 |
| **SciPy** | 1.11 | `PchipInterpolator` (curva OCV-SOC, monotônica sem overshoot) e `savgol_filter` (suavização + derivada na reconstrução de curvatura) |
| **pandas** | 2.0 | Telemetria como `DataFrame`; leitura de CSV/Excel |
| **pyarrow** | 14.0 | Exportação Parquet (preserva tipos, compacto) |
| **Plotly** | 5.18 | Todos os gráficos |
| **Dash** | 2.14 | Dashboard interativo |
| **pytest** | 7.4 | 45 testes |
| openpyxl | — | ⚠️ usado por `output/vehicle_dynamics_parameters_3dof.py` mas **não declarado** nas dependências |

**Não usa:** Numba, Cython, multiprocessing, nenhuma otimização de compilação. Os laços do
solver transiente são Python puro — daí os ~8 s por volta. É um ponto de melhoria conhecido e
fácil de defender ("8 s por volta é aceitável para varreduras de dezenas de configurações;
se eu precisasse de milhares, vetorizaria ou usaria Numba").

**Estruturas de dados:**
- Todos os blocos de parâmetro são `@dataclass(frozen=True)`: `TireParams`, `AeroParams`,
  `PowertrainParams`, `BatteryParams`, `SuspensionParams`, `DamperParams`, `BrakeParams`,
  `Vehicle`, `Track`. Imutabilidade → `dataclasses.replace()` em varreduras é seguro.
- `Track`: nome + array `s` (uniforme) + array `curvature` + flags `closed`/`width`.
  ⚠️ `width` é lido do JSON mas **nunca usado pela física** (só informativo).
- `LapResult`: dataclass com `lap_time`, `telemetry` (DataFrame), `energy_kwh`, `.summary()`.
- Configuração 100 % em JSON, com `encoding="utf-8-sig"` para tolerar BOM do Windows e chaves
  iniciadas por `_` tratadas como comentários e removidas (`clean()`).
- `BatteryParams` usa um truque: como o dataclass é `frozen`, o interpolador PCHIP é injetado
  em `__post_init__` via `object.__setattr__`.

**Versionamento: ⚠️ nenhum (ver §1).**

---

## 10. Validação — o que existe e o que NÃO existe

### 10.1 O que existe: 45 testes, 44 passando, 1 pulado

Rodei: `python -m pytest validation -q` → **44 passed, 1 skipped em 27,22 s**.

**Nível 1 — benchmarks analíticos** (`test_physics.py`, carro sintético sem aero e sem
sensibilidade de carga, para haver solução fechada):

| Teste | Referência analítica | Tolerância |
|---|---|---|
| `test_skidpad_analytical` | `v = √(μ·g·R)`, R = 9,125 m | 1 % |
| `test_straight_top_speed` | velocidade máxima = limite de rpm | 2 % |
| `test_powertrain_envelope` | Fx ≤ envelope torque×rpm/potência | 2 % |
| `test_friction_ellipse` | (Fx/Fx_max)² + (Fy/Fy_max)² ≤ 1 | 5 % |
| `test_energy_consistency` | E_elétrica = trabalho de tração / η | 1 % |
| `test_integration_step_convergence` | ds=1,0 vs ds=0,25 | 1 % |
| `test_awd_launches_harder_than_rwd` | a_x,max RWD = μ·0,55 (55 % do peso atrás) | 5 % |

**Este é o ponto mais forte do projeto tecnicamente.** Verificar contra solução fechada é o
padrão-ouro de verificação de código de simulação, e você fez isso de forma sistemática.

**Nível 2 — invariantes físicas** (`test_transient.py`):
- Soma das 4 cargas verticais = peso + downforce (< 2 % de erro)
- Balanço de momento da transferência lateral (< 10 %; erro real medido: 2,57 %)
- Direção correta da transferência (curva à esquerda carrega o lado direito)
- Rolagem < 3° e gradiente de rolagem entre 0,3 e 2,0 °/g (real: 0,82)
- Transiente ≥ 0,95× e ≤ 1,30× o QSS
- Desvio da linha central < 1 m (real: 0,71 m)
- Energia líquida = bruta − regenerada (5 %)

**Nível 3 — subsistemas:** bateria (monotonicidade OCV, limites de corrente/tensão, regen),
importação de pista (círculo sintético → κ ≈ 1/R, round-trips GPX/CSV), vertical
(equilíbrio estático, transmissibilidade ≈ 1 em baixa frequência e < 0,5 em alta, histograma
integra a 1), dashboard (todas as figuras constroem).

**Nível 4 — ordem de grandeza** (`test_against_known_laptimes.py`): skidpad entre 4,0 e 6,5 s,
autocross entre 30 e 65 s, energia entre 0,02 e 0,5 kWh.

### 10.2 ⚠️ O que NÃO existe: validação externa. Não afirme que existe.

**Sobre o OptimumLap — verifiquei especificamente porque você perguntou:**

Existe **infraestrutura** para a comparação, mas **nenhuma comparação foi feita**.
`validation/references.json` contém:

```json
{ "active": false,
  "description": "EXAMPLE - replace with your data and activate",
  "car": "examples/car_configs/fse_example.json",
  "track": "examples/track_configs/autocross_fsae.json",
  "model": "qss", "lap_time_s": 30.3, "rel_tolerance": 0.05,
  "source": "OptimumLap v1.x / fsgmatlab_v2" }
```

`"active": false`, `"description"` diz literalmente "EXAMPLE - replace with your data", e o
teste `test_external_references` **pula** ("no active reference"). Os 30,3 s são um valor de
exemplo, não um resultado de OptimumLap.

**Portanto:**
- ❌ **Não há correlação com dados de pista reais.**
- ❌ **Não há comparação executada contra o OptimumLap.**
- ❌ **Não há comparação executada contra o `fsgmatlab_v2` da equipe.**
- ✅ Há o *framework* de comparação, parametrizado, pronto para receber os dados.
- ✅ Há **um** elemento vindo de dado real: a curva **OCV-SOC da célula Molicel P45B**,
  transcrita dos pontos de datasheet a partir do projeto MATLAB `fsgmatlab_v2` (20 pontos,
  2,50–4,15 V/célula, platô em ~3,33 V, interpolação pchip). A imagem
  `Captura de tela 2026-07-26 234633.png` na raiz do projeto é o gráfico MATLAB dessa curva
  ("Courbe OCV-SOC — Cellule P45B (Datasheet)"), o que confirma a proveniência.
- ⚠️ O carro `fse_example.json` declara no próprio comentário: *"FICTIONAL EXAMPLE of an FSAE
  electric car — plausible values, NOT real data from any team."* Ou seja: **os resultados que
  o simulador produz hoje não são do seu carro real.**

**Isto é o item de maior risco em entrevista.** Se você disser "validei contra o OptimumLap" e
o entrevistador pedir os números, não há números. A postura correta — e que na verdade impressiona —
é: *"Verifiquei o código contra soluções analíticas fechadas e invariantes físicas: 44 testes
automatizados, incluindo skidpad contra v=√(μgR) com 1 % de tolerância e convergência de malha.
Validação contra dados externos ainda não fiz: o framework de comparação está no código,
parametrizado, mas eu não tinha os dados do OptimumLap e do carro real no mesmo formato.
Sei distinguir verificação de validação, e este projeto está verificado, não validado."*

**Ação de alto retorno antes de aplicar às vagas:** rodar UMA comparação real. Pegue os
parâmetros do carro da sua equipe, rode no OptimumLap e no seu QSS na mesma pista, preencha
`references.json`, ative, e rode o teste. Isso transforma um "não validado" em "correlacionado
com ferramenta de referência com desvio de X %" — e aí sim a palavra-chave
*simulation-test correlation* passa a ser honesta no CV.

---

## 11. ⚠️ Bugs, inconsistências e observações — encontre você, não o entrevistador

Ordenados por impacto. **Nada foi corrigido**, conforme sua instrução.

### B1 — Canal `f_traction` do transiente é fixo no eixo traseiro (bug real)

`solver.py`, no bloco de log (~linha 402):
```python
max(forces1.fx_r, 0.0),  max(-(forces1.fx_f + forces1.fx_r), 0.0),
```
A força de tração registrada é **sempre `fx_r`**, independentemente de `drive_type`.

**Verificado numericamente:** com `drive_type="fwd"` no autocross transiente,
`f_traction.max() = 0,0 N` enquanto `p_elec_kw.max() = 80,0 kW`. O carro está sendo tracionado a
plena potência e a telemetria registra tração zero. Como `motor_torque` é derivado de
`f_traction`, esse canal também fica zerado. Para `awd`, só a parcela traseira aparece.

**Impacto:** não afeta o tempo de volta (é só telemetria), mas invalida os gráficos de
powertrain do dashboard para configurações FWD e AWD. Correção de uma linha.

### B2 — Energia do QSS é bruta, a do transiente é líquida (inconsistência entre modelos)

Em `simulate_lap`, `energy_j = Σ(p_elec·dt)` é calculado **antes** do pós-processamento da
bateria, e `LapResult.energy_kwh` fica sendo a energia **bruta de tração**. Em
`simulate_lap_transient`, `energy_j += p_net·dt` onde `p_net = p_tração − p_regen` → **líquida**.

**Verificado:** QSS `result.energy_kwh` = 0,2295 kWh; bruta recalculada = 0,2308 kWh;
líquida (descontando 0,0103 kWh de regen) = 0,2205 kWh. O valor reportado é a bruta.

**Impacto:** comparar consumo de energia entre `qss` e `transient` compara grandezas diferentes.
Para um evento de Endurance FSE, onde energia é limitada por regulamento, isso importa. Os
canais de telemetria estão corretos nos dois casos — só o escalar `energy_kwh` e a linha
"Energy used" do resumo é que são inconsistentes.

### B3 — O solver transiente não faz largada parada

`_VX_MIN = 3.0 m/s` satura `vx` em todo lugar. Numa pista aberta, o perfil-alvo começa em
0,5 m/s mas o estado inicial vira `vx = 3,0 m/s`.

**Verificado:** aceleração de 75 m → QSS 5,107 s (partindo de 0,5 m/s), transiente **4,411 s**
(partindo de 3,0 m/s). O transiente é 0,7 s mais rápido porque **começa em movimento**.

**Impacto:** o evento de Aceleração da FSAE **não pode** ser simulado no modo transiente. Use
QSS para acceleration/skidpad e transiente para autocross/endurance. Vale saber isso antes de
alguém pedir "simula a acelerada".

### B4 — Viés sistemático de −2,57 % na transferência de carga lateral

Detalhado em §5.2. Causa: altura do CG da massa suspensa aproximada pela altura do CG total.
Torna o modelo levemente otimista em aderência.

### B5 — Duas definições de `a_y` no mesmo passo de integração

Em `_vehicle_forces`, os termos geométrico e não-suspenso da transferência de carga usam
`ay_est = vx·r`. Em `_derivatives`, o momento de rolagem usa `ay_chassis = v̇y + r·vx`.
As duas expressões só coincidem quando `v̇y = 0` (regime permanente).

**Impacto:** durante transições rápidas (entrada de curva, slalom), quando `v̇y` é grande, os
termos geométrico e não-suspenso da transferência de carga ficam **atrasados** em relação ao
momento de rolagem. Não é catastrófico (ambos são aproximações defensáveis), mas é uma
inconsistência interna que um engenheiro sênior pode notar lendo o código. Ter a resposta pronta
é melhor do que ser pego.

### B6 — Distribuição de massa suspensa usa a distribuição de peso total

`m_s_f = m_s · weight_dist_front`. A distribuição longitudinal da massa **suspensa** não é a
mesma do conjunto (as massas não-suspensas estão exatamente sobre os eixos). Aproximação
razoável, mas é uma aproximação — e está relacionada a B4.

### B7 — README com instrução errada (quebraria o fluxo de validação)

A seção "Validation against external references" do README diz para colocar `"ativo": true`
(português). O código lê `r.get("active")` (inglês). Seguir o README literalmente faria o teste
continuar sendo pulado silenciosamente. Resquício da tradução do projeto.

### B8 — Documentação desatualizada sobre o número de testes

`USER_GUIDE.md` diz "should end with `40 passed`". O real é **44 passed, 1 skipped**.

### B9 — Sem guarda de divergência numérica no transiente

A única proteção é `max_time = 300 s`. Se os ganhos do piloto levarem a instabilidade, o
simulador roda 300 000 passos antes de falhar. Não há verificação de `n` explodindo, de NaN,
ou de `vx` negativo.

### B10 — QSS: frenagem não respeita balanço de freio

`_backward_pass` usa `max_long_force` (os 4 pneus com carga igual). `brake_balance_front` só é
usado no transiente e na parcela de regen. Coerente com a hipótese de massa pontual, mas
significa que varrer `brake_balance_front` no QSS não muda nada além do regen.

### B11 — `openpyxl` não declarado nas dependências

`output/vehicle_dynamics_parameters_3dof.py` importa `openpyxl`, ausente de `requirements.txt` e
`pyproject.toml`. Esse script gera a planilha de parâmetros de dinâmica veicular para a equipe
preencher — bom artefato de trabalho em equipe, aliás, vale mencionar em entrevista.

### B12 — `Track.width` nunca é usado pela física

Lido do JSON, armazenado, e nunca consultado. Coerente com a ausência de otimização de trajetória.

### B13 — Amortecimento do rolagem: só usa coeficiente de baixa velocidade

`roll_damping_split` usa `c_ls_mean` = média de bump e rebound LS. Fisicamente defensável
(rolagem é movimento de baixa velocidade no amortecedor) e o próprio docstring justifica, mas
significa que os coeficientes HS **não têm nenhum efeito no tempo de volta** — só aparecem no
banco de 7 postes.

---

## 12. Perguntas prováveis de entrevista — e as respostas certas para ESTE código

### Sobre modelagem

**Q: "Quantos graus de liberdade tem seu simulador?"**
> Depende de qual dos três modelos. O QSS de massa pontual tem zero GDL dinâmicos — é uma
> solução algébrica com restrição de elipse de atrito. O solver transiente tem 4 GDL dinâmicos:
> longitudinal, lateral, guinada e rolagem, mais três estados cinemáticos de Frenet e um estado
> de atraso para a transferência longitudinal — 9 estados no total. E tenho um modelo vertical
> separado de 7 GDL — heave, pitch, roll e as 4 massas não-suspensas — mas ele hoje roda como
> banco de 7 postes virtual, desacoplado do solver de volta.

**Q: "Por que dois modelos em vez de um só bom?"**
> Porque eles respondem perguntas diferentes e o custo é uma ordem de grandeza. O QSS roda em
> ~1 s e é insensível a setup de suspensão — é a ferramenta certa para varrer massa, potência,
> ClA, relação de transmissão, e para comparar conceitos. O transiente roda em ~8 s e é a única
> ferramenta que responde "esta barra estabilizadora me deixa mais rápido?". Fiz a varredura:
> `arb_front` de 0 a 16 000 Nm/rad dá 32,603 / 32,466 / 32,529 s no transiente, e exatamente o
> mesmo tempo no QSS. Ou seja: usar QSS para trabalho de setup seria enganoso, e usar o
> transiente para varreduras grandes seria desperdício.

**Q: "Seu modelo é quasi-steady-state ou transiente?"**
> Tenho os dois e a diferença entre eles é medida: 30,667 s contra 32,466 s no meu autocross de
> 573 m, cerca de 6 %. Esses 6 % são o custo da transferência de carga com sensibilidade de
> carga mais as fases de transição, que o QSS não vê. No skidpad, onde o regime é praticamente
> permanente, a diferença cai — 4,606 contra 4,942 s.

**Q: "O que seu modelo NÃO captura?"** *(pergunta favorita — responda rápido e sem defensiva)*
> Três coisas grandes. Primeira: **comprimento de relaxação do pneu**. A força lateral aparece
> instantaneamente com o ângulo de escorregamento, então em manobras de alta frequência —
> slalom, chicane — o modelo é otimista. Tenho a inércia de guinada certa, mas não a dinâmica
> de construção de força no pneu. Segunda: **não há racing line**. O piloto virtual segue a
> linha central, com desvio máximo de 0,71 m, então ele não corta ápice — o que sozinho vale
> segundos. Terceira: **não há dinâmica vertical acoplada** — sem heave, sem pitch como GDL,
> sem perfil de irregularidades da pista. Além disso: sem slip ratio, sem diferencial, sem
> modelo térmico de pneu ou bateria.

**Q: "Como você trata a fase de mudança rápida de direção, tipo um slalom?"**
> Parcialmente. Tenho inércia de guinada `Izz`, então a resposta de guinada tem constante de
> tempo real, e tenho a rolagem como oscilador de 2ª ordem, então a transferência de carga
> elástica é atrasada — os dois efeitos que dominam a transição direita-esquerda. O que falta
> é o comprimento de relaxação do pneu: a força lateral responde instantaneamente ao ângulo de
> escorregamento. Então eu capturo a inércia do chassi mas não o atraso do pneu, e sei que isso
> me deixa otimista nessa manobra específica.

### Sobre pneus

**Q: "Que modelo de pneu você usa?"**
> Magic Formula lateral simplificada de três parâmetros — B, C, E — com o pico D dado por
> mu(Fz)·Fz, onde mu tem sensibilidade de carga linear. Com meus valores padrão, o pico de
> força lateral fica em 6,2° de ângulo de escorregamento e a rigidez de curva é B·C·D. O
> longitudinal é só o círculo de atrito com sensibilidade de carga — não tenho curva de slip
> ratio. O combinado é elipse de atrito, não Magic Formula combinada.

**Q: "De onde vêm seus coeficientes de pneu?"**
> São valores padrão típicos de slick FSAE, escritos à mão. Não foram ajustados a dados TTC.
> Isso está documentado no próprio código. A estrutura B/C/E é o ponto de entrada direto para
> dados de bancada — trocar os três números e a curva vira a do pneu real, sem tocar em mais
> nada. É deliberado: eu preferi uma estrutura honesta e vazia a fingir precisão com 20
> coeficientes inventados.

**Q: "O que é sensibilidade de carga e por que ela importa no seu modelo?"**
> É a queda do coeficiente de atrito com o aumento da carga vertical — no meu modelo,
> mu = mu_nom·(1 − 0,08·(Fz − Fz_ref)/Fz_ref) por pneu. Ela importa porque é o mecanismo pelo
> qual a transferência de carga custa tempo: o pneu externo ganha carga mas perde mu, e não
> compensa a perda do interno. Sem sensibilidade de carga, transferir carga seria de graça e
> barras estabilizadoras não teriam efeito nenhum no tempo de volta.

### Sobre método numérico

**Q: "Como você resolve a velocidade ao longo da trajetória?"**
> Algoritmo clássico de três passagens no domínio da distância. Primeiro o limite de curva em
> cada ponto, por ponto fixo com relaxação de 0,5 — precisa ser iterativo porque a downforce
> depende de v e a aderência depende da carga. Depois uma passagem para frente a partir dos
> ápices, integrando v² = v₀² + 2·(F/m)·ds, que é exato para força constante no intervalo.
> Depois uma passagem para trás com a força de frenagem. O perfil final é o mínimo ponto a ponto.

**Q: "Como você trata os ápices?"**
> Não detecto ápices explicitamente. As passagens começam no mínimo global do limite de curva —
> que é garantidamente um ápice — e dão duas voltas em pista fechada para garantir periodicidade
> da condição inicial. Os outros ápices se resolvem sozinhos no mínimo ponto a ponto: cada
> mínimo local do limite de curva vence a comparação e vira condição inicial das duas passagens
> que passam por ele.

**Q: "Você verificou convergência?"**
> Sim, nas duas dimensões. Malha espacial no QSS: ds de 1,0 a 0,1 m muda o tempo de volta de
> 30,731 para 30,609 s, 0,4 %, monotônico. Tem um teste automatizado que falha se passar de 1 %.
> Passo temporal no transiente: dt de 2 ms a 0,5 ms muda o tempo em 0,8 milissegundo, 0,0025 % —
> o RK4 está bem folgado a 1 ms.

**Q: "Por que RK4 de passo fixo e não um integrador adaptativo?"**
> Porque as entradas do piloto são descontínuas — a troca entre acelerador e freio é um degrau.
> Um integrador adaptativo com controle de erro colapsaria o passo em cada descontinuidade, o
> que custa muito tempo e não melhora a física, porque a descontinuidade é real, não numérica.
> Passo fixo me dá custo determinístico e robustez. E eu verifiquei que o erro de discretização
> é desprezível no passo que uso.

### Sobre aerodinâmica (esperada, dado seu histórico)

**Q: "Como o modelo aero está implementado e por que tão simples?"**
> ClA e CdA constantes, downforce e arrasto proporcionais a v², balanço aero dianteiro como
> constante. É deliberadamente o mais simples possível, porque o solver de volta não tem os
> graus de liberdade que alimentariam um aeromap: sem heave e sem pitch como estados, um mapa
> de ride height não teria entrada. Colocar um aeromap num modelo sem dinâmica vertical seria
> precisão falsa. A sequência correta de desenvolvimento é acoplar primeiro o modelo vertical
> de 7 GDL que eu já tenho implementado, e só depois o aeromap passa a fazer sentido.

### Sobre validação (a mais perigosa — treine esta)

**Q: "Você validou seu simulador?"**
> Vou ser preciso na distinção: **verifiquei**, não **validei**. Verificação é o código resolver
> corretamente as equações que eu escrevi — isso eu tenho: 44 testes automatizados, incluindo
> benchmarks analíticos fechados, como skidpad contra v = √(μgR) com 1 % de tolerância, e
> convergência de malha e de passo de tempo. Validação é o modelo corresponder à realidade —
> isso eu ainda não tenho. O framework de comparação com referência externa está no código,
> parametrizado por JSON, mas não está preenchido: eu não tinha o carro real e o OptimumLap no
> mesmo conjunto de parâmetros. É o próximo passo e sei exatamente como fazer.

**Q: "Como você compararia com o OptimumLap?"**
> O QSS é diretamente comparável — mesma filosofia de massa pontual com envelope de aderência —
> então esperaria concordância dentro de poucos por cento, e qualquer discrepância maior
> apontaria diferença de parâmetro, não de física. O transiente não é comparável com
> OptimumLap por construção; ele só faz sentido comparar contra dados reais de pista ou contra
> uma ferramenta transiente. Já deixei essa distinção codificada: o arquivo de referências tem
> um campo `model` justamente para separar as duas comparações.

**Q: "Que erros você conhece no seu próprio modelo?"**
> Vários, e conhecer é parte do trabalho. O mais interessante: o fechamento do momento de
> transferência de carga lateral tem viés sistemático de −2,57 %, constante em todo o range de
> aceleração lateral. Rastreei a causa: uso a altura do CG total como braço da massa suspensa,
> quando o correto seria a altura do CG da massa suspensa — que para o meu carro dá 0,2884 m em
> vez de 0,28 m. O efeito é subestimar a transferência, o que torna o modelo levemente otimista
> em aderência. Não corrigi ainda porque muda todos os tempos de referência e eu quero fazer a
> correção junto com o refactor do modelo vertical.

### Sobre o powertrain elétrico (diferencial do seu projeto)

**Q: "O que muda num lap time simulator para carro elétrico?"**
> Três coisas concretas no meu código. Primeira: o limite não é curva de torque de motor a
> combustão com marchas, é envelope torque×rpm com transmissão de relação única mais um teto de
> potência **elétrica** — 80 kW pelo regulamento Formula Student — aplicado como
> P_mecânica = P_elétrica·η. Segunda: **frenagem regenerativa**, limitada pelo mínimo entre o
> envelope de torque de regen, a parcela de frenagem no eixo motriz, e a potência de recarga que
> a bateria aceita. Terceira: **modelo de bateria com realimentação** — circuito equivalente
> OCV(SOC) mais resistência interna, com a curva OCV-SOC da célula interpolada por PCHIP. No
> solver transiente o SOC é integrado dentro do laço e realimenta o limite de potência
> disponível: bateria fraca no fim do Endurance = carro mais lento. Isso não existe em
> simulador de carro a combustão.

**Q: "De onde vem a curva OCV-SOC?"**
> Do datasheet da célula Molicel P45B, 20 pontos entre 2,50 e 4,15 V por célula com platô em
> ~3,33 V, transcrita do projeto MATLAB da minha equipe onde ela já tinha sido levantada e
> conferida. Interpolo com PCHIP, não spline cúbica, porque PCHIP é monotônica e não gera
> overshoot — numa curva OCV, overshoot criaria tensão fisicamente impossível. É o mesmo
> algoritmo do `pchip` do MATLAB, então os dois projetos dão o mesmo resultado.

### Sobre engenharia de software

**Q: "Como você organizou o código?"**
> Separação entre parâmetros e física. Todo bloco de parâmetro é um dataclass congelado
> carregado de JSON; a física é função pura que recebe o veículo e o estado. A imutabilidade não
> é estética: ela permite usar `dataclasses.replace` para gerar variantes do carro em varreduras
> de setup sem risco de contaminar o objeto original — e tem um teste que verifica exatamente
> isso. A telemetria sai como DataFrame do pandas e exporta para CSV e Parquet, então o
> pós-processamento pode ser em Python, MATLAB ou Excel.

**Q: "Este projeto está no GitHub?"** ← **prepare-se, você vai ouvir esta**
> *(Situação atual: não está sob git. Resolva isso antes de aplicar.)*

---

## 13. Limitações honestas e roteiro de desenvolvimento

### 13.1 As limitações, em ordem de impacto no tempo de volta

1. **Sem otimização de trajetória (racing line).** O piloto segue a linha central. Num autocross
   FSAE de 3,5 m de largura, cortar ápice vale facilmente 1–3 % do tempo. É a maior fonte de
   erro absoluto do modelo.
2. **Sem validação contra dados reais.** Todos os números são de um carro fictício.
3. **Sem comprimento de relaxação do pneu.** Otimista em manobras de alta frequência.
4. **Coeficientes de pneu não ajustados a TTC.** A aderência absoluta é um chute plausível.
5. **Sem GDL vertical no solver de volta** — logo, sem aeromap, sem efeito de irregularidades,
   sem heave/pitch reais.
6. **Sem slip ratio, sem diferencial, sem torque vectoring por roda.**
7. **Sem modelo térmico** de pneu, motor, inversor ou bateria — relevante para Endurance.
8. **Sem otimização de tempo mínimo.** O tempo transiente é o tempo do piloto virtual, com o
   eixo traseiro chegando a 11,1° de escorregamento contra um pico de 6,2° — ou seja, o piloto
   virtual não é ótimo.
9. **Performance:** ~8 s por volta transiente em Python puro.

### 13.2 O caminho para 7 GDL acoplado — o que já existe e o que falta

**Já existe** (é a boa notícia, e é o que responder se perguntarem):
- Plant vertical completo de 7 GDL em `physics/vertical.py`, com RK4, testado (equilíbrio
  estático, transmissibilidade, histograma).
- Amortecedores não-lineares de 4 regiões com continuidade no bypass, testados.
- Rigidez vertical do pneu como parâmetro.
- Inércias `Ixx`, `Iyy` já no schema do JSON e já preenchidas no carro exemplo.
- Geometria de canto (`_corner_geometry`) mapeando posições, wheel rates, massas não-suspensas
  e motion ratios.

**O que falta para acoplar:**
1. **Entrada de pista vertical.** Hoje `Track` tem só `s` e `curvature`. Faltam elevação,
   banking e perfil de irregularidades por canto — o "monster file" que o documento de projeto
   `01_chassissim...` descreve. Sem esse dado, acoplar o modelo vertical num solver de volta
   não acrescenta nada, porque a excitação seria zero. **Este é o gargalo real, e é de dados,
   não de código.**
2. **Fundir os vetores de estado.** Substituir o GDL de rolagem isolado e o atraso `tau_pitch`
   pelos estados reais de heave/pitch/roll do modelo vertical, chegando a ~19 estados.
3. **Fechar o laço Fz → pneu.** Hoje as cargas por canto vêm da decomposição analítica
   (elástica/geométrica/não-suspensa); no modelo acoplado viriam da deflexão real do pneu,
   `Fz = Fz_estático + k_t·(z_pista − z_u)`. Isso elimina B4 automaticamente, porque a altura
   do CG suspenso deixa de ser uma aproximação.
4. **Numérica.** Wheel hop a ~12–15 Hz exige dt ≤ 0,5 ms; o sistema fica mais rígido (razão
   de frequências heave 2,9 Hz vs. hop ~13 Hz). O RK4 explícito de passo fixo provavelmente
   ainda serve, mas o custo por volta sobe para ~1–2 minutos em Python puro — o que torna a
   vetorização/Numba obrigatória, não opcional.
5. **Aeromap.** Só depois de (2), quando ride height dianteiro e traseiro forem estados.

### 13.3 Próximos passos, priorizados por retorno para o seu objetivo

| Prioridade | Ação | Por quê |
|---|---|---|
| 🔴 1 | `git init` + repositório publicável | Vão te pedir o link |
| 🔴 2 | Uma comparação real contra OptimumLap com o carro da equipe, preenchendo `references.json` | Converte "não validado" em correlação quantificada; libera a palavra-chave *correlation* no CV |
| 🟠 3 | Corrigir B1 (`f_traction`) e B2 (energia bruta/líquida) | Correções de poucas linhas, removem inconsistências fáceis de detectar |
| 🟠 4 | Criar um `car_config` com os parâmetros reais do seu carro FS | Poder dizer "simulei o meu carro" em vez de "um carro fictício" |
| 🟡 5 | Comprimento de relaxação do pneu (EDO de 1ª ordem em Fy, uma linha de estado por eixo) | Barato e ataca diretamente a crítica de "transiente de mudança de direção" |
| 🟡 6 | Ajustar B, C, E a dados TTC, se a equipe tiver acesso | Ganho grande de credibilidade por esforço baixo |
| 🟢 7 | Otimização de trajetória (mínima curvatura) | Maior ganho de fidelidade, maior esforço |
| 🟢 8 | Acoplamento vertical 7 GDL | Projeto grande; só depois de 1–7 |

---

## 14. Ficha de números para decorar

| Grandeza | Valor | Fonte |
|---|---|---|
| Linhas de Python (pacote + testes) | 2 913 + 827 = **3 740** | contagem |
| Testes | **44 passando, 1 pulado** | execução |
| Modelos | QSS 0 GDL / transiente 4 GDL dinâmicos / vertical 7 GDL desacoplado | leitura do código |
| Estados do solver transiente | **9** | `solver.py` |
| Estados do modelo vertical | **14** (7 GDL) | `vertical.py` |
| Autocross exemplo | 573 m | execução |
| Tempo QSS / transiente | **30,667 s / 32,466 s (+5,9 %)** | execução |
| Skidpad QSS / transiente | 4,606 s / 4,942 s | execução |
| CPU por volta | ~1 s / ~8 s | execução |
| Convergência de malha (ds 1,0 → 0,1 m) | **0,40 %** | medição |
| Convergência temporal (dt 2 → 0,5 ms) | **0,0025 %** | medição |
| Sensibilidade a `arb_front` (transiente) | 0,14 s entre 0 e 16 kNm/rad; ótimo em 8 kNm/rad | medição |
| Sensibilidade a `arb_front` (QSS) | **0,000 s** — insensível por construção | medição |
| Pico de força lateral do pneu | **α = 6,20°** | cálculo |
| Rigidez de rolagem total (carro exemplo) | 41 313 Nm/rad | cálculo |
| Distribuição de rigidez de rolagem dianteira | **53,7 %** (vs. 47 % de peso → subesterçante) | cálculo |
| Gradiente de rolagem | **0,82 °/g** | cálculo |
| Frequência natural de heave | **≈ 2,88 Hz** | cálculo |
| Viés no fechamento do momento de transferência lateral | **−2,57 %** | medição |
| Velocidade máxima (limite de rpm) | 147,4 km/h | cálculo |
| Limite de potência | 80 kW (regulamento FS) | config |
| Pack de bateria | 88s4p, célula P45B, 4,5 Ah, curva OCV-SOC PCHIP de 20 pontos | config |

---

*Documento gerado a partir da leitura integral e execução do código em C:\Users\trora\OneDrive\FS\LapTimeSimu.
Nenhum arquivo do projeto foi modificado.*
