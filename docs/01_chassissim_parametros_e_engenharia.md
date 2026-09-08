# Engenharia por trás do ChassisSim — Parâmetros e Metodologia

> Documento de referência para a construção de um lap time simulator próprio, inspirado no ChassisSim, adaptado para powertrain elétrico (FSE).

---

## 1. Filosofia do ChassisSim (o que o torna diferente)

A maioria dos lap time simulators "de entrada" (ex: OptimumLap, Clemson MATLAB Lap Sim, e o núcleo do seu próprio `fsgmatlab_v2`) usa uma abordagem **quasi-steady-state (QSS)** com modelo de **massa pontual**: em cada ponto da pista, calcula-se a aceleração máxima possível a partir de um diagrama G-G (elipse de atrito), sem considerar inércias de guinada/arfagem/rolagem nem a dinâmica da suspensão. É rápido, barato computacionalmente, e cobre ~80% do valor com ~20% do esforço — por isso é o padrão de mercado para otimização rápida de setup e comparações relativas.

O ChassisSim se diferencia por usar um **motor de dinâmica veicular multi-corpo (multi-body) com simulação transiente**: as equações de movimento são integradas no tempo, capturando explicitamente as fases de transição (frenagem → entrada de curva → meio de curva → saída de curva → aceleração), a dinâmica de transferência de carga via molas/amortecedores reais (não instantânea), e efeitos de pitch/roll/heave. O mesmo motor numérico roda tanto o lap time simulation quanto o modo "driver-in-the-loop" (simulador interativo), garantindo consistência entre os dois.

Uma peça central da filosofia ChassisSim é o **"monster file"**: um arquivo ASCII (delimitado por espaço/tab) contendo o perfil de curvatura e o perfil de solo (bumps) da pista — tipicamente reconstruído a partir de dados reais de telemetria (GPS + acelerômetros, via MoTeC). O mesmo mecanismo é usado para fazer engenharia reversa dos parâmetros do carro a partir de dados de pista reais, comparando a simulação com a volta real.

**Existem, portanto, dois níveis de fidelidade que valem a pena distinguir no seu projeto:**
1. **QSS / massa pontual** — rápido, ótimo para primeira validação e sweeps de setup.
2. **Transiente (estilo ChassisSim)** — modelo de bicicleta 3-DOF ou superior, com transferência de carga dinâmica via suspensão — necessário para capturar efeitos de amortecedor, resposta transiente e para o dashboard "estilo telemetria" fazer sentido (senão os traços ficam artificialmente "limpos").

---

## 2. Parâmetros do veículo (car model)

### 2.1 Massa e geometria
| Parâmetro | Descrição |
|---|---|
| Massa total (mt) | kg |
| Massa não-suspensa dianteira/traseira (umf, umr) | kg — assumida igualmente dividida entre lados |
| Fator de distribuição de peso no eixo dianteiro (wdf) | fração do peso total no eixo frontal |
| Fator de distribuição de peso lateral (wdl) | fração no lado esquerdo |
| Altura do CG | m |
| Posição longitudinal do CG | distância aos eixos dianteiro/traseiro |
| Entre-eixos (wheelbase) | m |
| Bitola dianteira/traseira (track width) | m |
| Momentos de inércia (Izz guinada, Iyy arfagem, Ixx rolagem) | kg·m² — essenciais para o modelo transiente |

A partir de `wdf` e `wdl`, calcula-se a massa em cada canto:
```
m_fl = mt · wdf · wdl
m_fr = mt · wdf · (1 - wdl)
m_rl = mt · (1 - wdf) · wdl
m_rr = mt · (1 - wdf) · (1 - wdl)
```
E a massa suspensa por canto = massa do canto − metade da massa não-suspensa do eixo correspondente.

### 2.2 Suspensão (geometria e rigidez)
- **Motion ratio** (relação deslocamento roda / deslocamento amortecedor) por eixo
- **Rigidez das molas** dianteira/traseira [N/m]
- **Rigidez das barras estabilizadoras (ARB)** dianteira/traseira
- **Centros de rolagem** (roll centers) dianteiro/traseiro
- **Curva de ganho de câmber** vs curso de suspensão
- **Ângulos estáticos**: cambagem, cáster, convergência (toe)
- **% anti-dive / anti-squat**
- **Batentes de curso** (bump stops) — curva de força não-linear no fim de curso

A partir da rigidez e das massas suspensas, calcula-se a frequência natural e o amortecimento crítico de cada eixo:
```
ω = √(MR² · K / m_sprung)          (rad/s)
C_crítico = 2 · √(m_sprung · K)     (Ns/m)
razão de amortecimento = C_atual / C_crítico
```
Faixas de referência: <0.5 → filtragem de solavancos; 0.5–1.0 → controle de carroceria; >1.0 → geração de temperatura no pneu.

### 2.3 Amortecedores (dampers)
- Curva força × velocidade, **não-linear em 4 regiões**: compressão baixa velocidade (LS bump), compressão alta velocidade (HS bump), extensão baixa velocidade (LS rebound), extensão alta velocidade (HS rebound)
- **Bypass**: velocidade de transição entre regime de baixa e alta velocidade
- Ferramentas avançadas do ChassisSim (7-post rig, shock speed histogram) usam essas curvas para avaliar a razão de transmissibilidade (output/input) em diferentes frequências — útil se você quiser um módulo de análise de setup além do lap time puro, mas **não é estritamente necessário para lap time simulation** (ver seção 5).

### 2.4 Pneus
- Modelo de força lateral e longitudinal em função de slip angle / slip ratio (Magic Formula/Pacejka simplificada, ou curva normalizada de coeficiente de atrito × carga)
- **Sensibilidade de carga vertical** (load sensitivity) — a força de pico não escala linearmente com a carga normal, ponto crítico de realismo
- Coeficiente de atrito de pico e residual
- Raio efetivo (loaded radius) e raio livre
- Pressão de referência e sensibilidade térmica (opcional, alta-fidelidade)
- No ChassisSim, essas curvas podem ser obtidas por engenharia reversa a partir de dados reais de telemetria (tire force modelling toolbox) — para você, o ponto de partida realista é a base de dados **TTC (Tire Test Consortium)**, comum em FSAE.

### 2.5 Aerodinâmica
- Coeficiente de downforce (Cl) e arrasto (Cd) em função da velocidade
- Sensibilidade ao ride height dianteiro/traseiro (mapa aerodinâmico — "aeromap")
- Balanço aerodinâmico dianteiro/traseiro (%)
- Área frontal de referência

### 2.6 Powertrain — adaptado para elétrico (a principal diferença vs. ChassisSim original)
O ChassisSim nasceu para motores a combustão. Para o seu FSE, substitua a curva de torque de motor a combustão + embreagem por:
- **Curva de torque × rotação do(s) motor(es) elétrico(s)** — envelope contínuo e envelope de pico (limitado termicamente/correntemente)
- **Mapa de eficiência do motor/inversor** (torque × rpm → eficiência %)
- **Relação de transmissão** (redução simples, típica em FSE)
- **Arquitetura do powertrain**: motor único traseiro, motor duplo com torque vectoring, etc. — deixe isso **parametrizável**, já que o seu carro atual usa motor único traseiro mas o simulador deve ser genérico
- **Frenagem regenerativa**: torque de regeneração em função da velocidade e do limite de corrente de recarga da bateria
- **Modelo de bateria**: capacidade (Ah), tensão nominal, resistência interna, curva **OCV-SOC** (você já validou uma curva assim com interpolação `pchip` para o pack P45B — reaproveitável), limites de corrente de descarga/carga, limites térmicos
- **Diferencial** (se aplicável — tipo, pré-carga)

### 2.7 Freios
- Balanço de frenagem dianteiro/traseiro (%)
- Torque máximo de frenagem por eixo
- Pressão máxima do sistema

### 2.8 Rodas e pneus (dimensional)
- Diâmetro e largura do pneu, diâmetro da roda

---

## 3. Parâmetros de pista (track)

- **Perfil de curvatura em função da distância percorrida** — a "espinha dorsal" de qualquer lap time simulator
- **Perfil de elevação e bumps** (superfície) — necessário apenas se você implementar a dinâmica vertical (heave/pitch) de alta-fidelidade
- **Largura da pista** — necessária se quiser otimizar a trajetória (racing line) em vez de assumir a linha central
- **Formas de gerar a pista**:
  1. Importação de dados reais de GPS/IMU de telemetria, com reconstrução de curvatura via processamento de sinal (derivada do heading em relação à distância, suavizada — você já usa filtro Savitzky-Golay no projeto MATLAB, reaproveitável aqui)
  2. Definição manual segmento a segmento (retas + curvas de raio constante + transições tipo clotoide)
  3. Importação de arquivos de traçado (GPX/KML) de apps de mapeamento

---

## 4. Modelo de piloto
- Aplicação de acelerador e freio — pode ser otimizada automaticamente para tempo mínimo (via solver de otimização) ou usada a partir de dados reais de telemetria
- Trajetória (racing line) — fixa (linha central) ou otimizada (mínima curvatura / tempo mínimo)

---

## 5. Metodologia numérica: QSS vs Transiente

| | Quasi-Steady-State (massa pontual) | Transiente (estilo ChassisSim) |
|---|---|---|
| Graus de liberdade | 0 (só G-G) | 3 (bicicleta: long., lat., guinada) até 7+ (multi-corpo completo) |
| Captura transições de curva | Não | Sim |
| Transferência de carga | Instantânea (equilíbrio) | Dinâmica, via molas/amortecedores |
| Custo computacional | Muito baixo | Médio a alto |
| Precisão em setups de suspensão | Baixa | Alta |
| Uso típico | Comparações rápidas, otimização de potência/aero/massa | Ajuste fino de setup, correlação com dados reais |

Uma abordagem intermediária amplamente usada na indústria (e recomendada como base do seu projeto) é o **modelo de bicicleta 3-DOF integrado no domínio da distância ou do tempo**, com transferência de carga lateral/longitudinal calculada a partir da rigidez de rolagem (derivada de mola + ARB + motion ratio) — captura a maior parte do ganho de realismo do ChassisSim sem exigir um modelo multi-corpo completo de 7+ DOF (que só se justifica se você quiser também analisar comportamento de amortecedor tipo "7-post rig", não apenas lap time).

---

## 6. Saídas e telemetria (estilo dashboard F1)

- Traço de velocidade vs distância/tempo
- Diagrama G-G (aceleração lateral × longitudinal)
- Traços de aceleração lateral/longitudinal vs distância
- RPM do motor, torque, potência instantânea
- SOC da bateria, tensão, corrente
- Ângulo de direção
- Posição de acelerador/freio (0–100%)
- Delta time (comparação entre setups ou voltas)
- Mapa da pista colorido por velocidade/aceleração
- Histograma de velocidade de amortecedor (shock speed histogram) — opcional, alta-fidelidade
- Stability index (indicador de sub/sobre-esterço) — opcional

---

## 7. Fontes consultadas
- chassissim.com (páginas institucionais, toolboxes, monster file, abordagem de lap time simulation)
- "Vehicle Dynamics Simulation with ChassisSim" — Erich Policarpo (estudo de caso completo com equações de massa/mola/amortecedor)
- Duke FSAE — "All models are wrong, but..." (comparação QSS vs transiente em contexto FSAE)
- Wisconsin Racing — WR-217e Powertrain Architecture, Simulation and Controls (modelo QSS de bicicleta aplicado a FSAE elétrico)
- LinkedIn/Victor Cortés Abad — "Laptime simulator: mass-point quasi-steady state"
