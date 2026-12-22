# Física do Motor Digital — Nissan Skyline GT-R R34

## 1. Motor-alvo

O alvo escolhido é o **Nissan Skyline GT-R R34 V-Spec II Nür (BNR34, 2002)**, com o **RB26DETT em especificação N1**.

Dados de partida:

- seis cilindros em linha, DOHC, 24 válvulas;
- cilindrada de 2.568 cm³;
- diâmetro × curso: 86,0 × 73,7 mm;
- taxa de compressão geométrica: 8,5:1;
- ordem de ignição: 1-5-3-6-2-4;
- seis borboletas individuais;
- dois turbocompressores em paralelo, um para cada grupo de três cilindros;
- potência oficial: 280 PS a 6.800 rpm;
- torque oficial: 392 N·m a 4.400 rpm;
- versão Nür: bloco N1 reforçado, internos balanceados/reforçados e turbos N1 com rotores metálicos.

A potência oficial era limitada pelo acordo japonês da época; valores reais de carros originais saudáveis são frequentemente relatados acima disso. Portanto, 280 PS será uma referência de catálogo, não uma verdade física absoluta para calibração.

### Convenções e parâmetros ainda faltantes

Convenção inicial de fase: `θ = 0°` é o PMS de combustão do cilindro 1; o ciclo completo vai de 0° a 720°, com rotação positiva no sentido normal do motor. Com raio de manivela `r`, comprimento de biela `l`, offset do pino `e` e posição do pistão `x` medida do centro do virabrequim em direção ao cabeçote, usaremos a cinemática exata correspondente e `V(θ) = V_c + A_p·[(r+l) - x(θ)]` no caso sem offset, conferindo o sinal de `dV/dθ` por teste.

Comprimento de biela de referência encontrado: **121,5 mm** centro a centro. Fonte: listagens de bielas/pistões aftermarket para RB26 indicando comprimento OEM de 121,5 mm; confiança média, ainda sem confirmação em manual Nissan. Ainda precisam ser levantados e registrados com fonte/confiança antes de virarem “verdade” do modelo: offset do pino, massas alternativas e rotativas, inércia do volante e acessórios, volumes de plenum/corredores/coletores, diâmetros e perfis de levantamento das válvulas, tempos de abertura/fechamento, pressão de boost de fábrica da versão N1/Nür e raio efetivo do pneu usado só para refletir a carga de estrada no rolo. Parâmetro desconhecido entra como estimativa rotulada, nunca como dado de fábrica inventado.

Teste de sanidade mecânica: num seis em linha com manivelas a 120° e ordem 1-5-3-6-2-4, forças e momentos alternativos de primeira e segunda ordem devem se cancelar. Oscilação forte dessas ordens sem combustão, a rotação constante, indica erro de fase/defasagem.

## 2. Primeira decisão: fronteira do sistema

Começaremos simulando **somente o motor, com embreagem, caixa de marchas e dinamômetro virtual**, não o carro inteiro. A arquitetura do ambiente em tempo real está em `AMBIENTE.md`.

Entradas iniciais:

- posição do acelerador;
- rotação imposta ou torque de carga do dinamômetro;
- pressão e temperatura do ar ambiente;
- combustível, octanagem e temperatura;
- temperatura inicial do motor, óleo e líquido de arrefecimento;
- pressão alvo de turbo e comandos da ECU.

Saídas:

- torque e potência no virabrequim;
- pressão, temperatura, massa e composição em cada cilindro;
- vazão de ar e combustível;
- pressão e temperatura de admissão e escape;
- rotação e eficiência dos turbos;
- temperaturas e perdas por atrito;
- pulsos de pressão que depois gerarão o som;
- limites de detonação, temperatura e tensão mecânica.

A caixa entra apenas como fronteira mecânica e carga refletida. Só depois, se quisermos, conectaremos ATTESA E-TS, pneus e carroceria.

## 3. Variáveis de estado

O simulador precisa saber, a cada instante, pelo menos:

### Mecânica

- ângulo do virabrequim, θ;
- velocidade angular, ω = dθ/dt;
- aceleração angular, α = dω/dt;
- posição, velocidade e aceleração de cada pistão;
- ângulo e forças em cada biela;
- torque instantâneo de cada cilindro;
- energia cinética do conjunto rotativo.

### Gás em cada cilindro

- massa total e massa de cada espécie química;
- volume;
- pressão;
- temperatura;
- energia interna;
- fração queimada;
- massa de gases residuais;
- λ local/global;
- avanço e estado da chama.

### Admissão e escape

- pressão, temperatura, densidade e vazão em cada volume/tubo;
- levantamento das válvulas;
- abertura das seis borboletas;
- pressão antes/depois do intercooler;
- contrapressão do escape;
- ondas de pressão nos coletores.

### Turbos

- rotação de cada eixo;
- pressão e temperatura na entrada/saída do compressor;
- pressão e temperatura na entrada/saída da turbina;
- vazão mássica;
- eficiência do compressor e da turbina;
- abertura das wastegates;
- inércia dos rotores.

### Térmica e lubrificação

- temperatura de pistões, cabeçote, bloco, válvulas e turbos;
- temperatura e viscosidade do óleo;
- temperatura do líquido de arrefecimento;
- espessura do filme de óleo nos mancais e anéis;
- perdas por atrito em cada subsistema.

## 4. Leis físicas por camada

### 4.1 Geometria e cinemática

Antes de existir força, precisamos saber onde cada peça está.

Para cada cilindro, com raio da manivela `r`, comprimento da biela `l` e ângulo `θ`, a posição do pino do pistão em relação ao centro do virabrequim é:

```text
x(θ) = r·cos(θ) + sqrt(l² - r²·sin²(θ))
```

Disso derivamos:

- deslocamento do pistão;
- volume instantâneo do cilindro;
- velocidade e aceleração do pistão;
- ângulo da biela;
- força lateral contra a parede do cilindro;
- relação entre força no pistão e torque no virabrequim.

Os seis cilindros serão deslocados conforme a geometria do virabrequim e a ordem 1-5-3-6-2-4. Em um seis em linha quatro tempos, há uma combustão a cada 120° de virabrequim.

### 4.2 Leis de Newton e dinâmica rotacional

A pressão empurra o pistão:

```text
F_gás = (P_cilindro - P_cárter) · A_pistão
```

Mas o pistão também tem massa, então parte da força acelera e desacelera o conjunto:

```text
ΣF = m·a
```

No virabrequim, a inércia efetiva varia com o ângulo por causa das massas alternativas. Com `J(θ)` representando essa inércia equivalente:

```text
J(θ)·α + ½·(dJ/dθ)·ω² = τ_líquido
```

O segundo termo é a armadilha clássica de tratar o motor como um volante de inércia constante. Também trataremos partida, motor parado e motor morrendo como regimes próprios, sem divisões por `ω`/rpm desprotegidas.

Aqui `J(θ)` já inclui volante, virabrequim, massas alternativas equivalentes e inércia rotacional própria das bielas. Portanto, `τ_líquido` contém somente:

- torque dos gases;
- atrito;
- acessórios;
- carga externa transmitida por embreagem/caixa/dinamômetro.

Somar também um “torque de inércia dos pistões e bielas” do lado direito contaria a mesma inércia duas vezes. Isso vale só para a dinâmica rotacional: ao calcular força na biela, força lateral na saia do pistão, cargas nos mancais e atrito dependente de carga, a parcela `m_alt·a_pistão` continua entrando normalmente.

É essa equação que fará a rotação oscilar dentro do ciclo em vez de permanecer artificialmente constante.

### 4.3 Conservação de massa

Nada de ar ou combustível aparece do nada:

```text
dm/dt = vazão_entrada - vazão_saída
```

Isso vale para cilindros, coletores, intercooler, turbos, escape e cárter. Na E4, com zona única + Wiebe, acompanharemos apenas três pseudoespécies — ar fresco, combustível e produtos queimados/residuais — porque ainda não há temperatura separada de zona queimada nem cinética para calcular CO/NOx fisicamente. A massa de cada pseudoespécie será conservada separadamente nas fronteiras, inclusive com fluxo reverso. Espécies detalhadas entram só quando o modelo de combustão sustentar isso.

### 4.4 Conservação de energia

A primeira lei da termodinâmica é o coração do cilindro:

```text
dU/dt = Q_combustão - Q_paredes - P·dV/dt + Σ(ṁ_entrada·h_upwind) - Σ(ṁ_saída·h_upwind)
```

Em palavras:

- a combustão adiciona energia;
- as paredes roubam calor;
- o pistão transforma parte da energia em trabalho;
- válvulas abertas transportam massa e **entalpia** `h = u + P/ρ` — ou entalpia de estagnação quando a energia cinética importar — nunca apenas energia interna `u`;
- a referência de entalpia do combustível e o calor latente de evaporação serão definidos uma única vez, para não descontar evaporação duas vezes junto ao poder calorífico inferior (PCI/LHV);
- em mistura rica (`λ < 1`), `Q_combustão` queimará apenas a massa de combustível limitada pelo ar estequiométrico disponível; o excesso permanece como combustível não queimado, resfria a mistura e sai no escape. Se `h_upwind` for entalpia sensível e a combustão entrar como `Q_combustão`, a auditoria global somará energia térmica interna + energia química remanescente (`m_comb·PCI`) para não fingir desaparecimento de energia.

O trabalho indicado de um ciclo continua sendo:

```text
W = ∮ P dV
```

### 4.5 Propriedades dos gases

Começaremos com gás ideal de composição variável:

```text
P·V = m·R_mistura·T
R_mistura = R_universal / M_mistura
```

Desde a E4, `c_p(T)` e `c_v(T)` dependerão de temperatura e pseudoespécie. Cada pseudoespécie terá composição mássica fixa declarada — por exemplo ar fresco como mistura padrão N₂/O₂ e produtos como CO₂/H₂O/N₂ de queima estequiométrica completa — e seus polinômios serão combinação linear dos polinômios reais dessas espécies, não coeficientes chutados do zero. Usar `γ` constante até a temperatura de combustão geraria picos irreais de pressão/temperatura. Refinamentos posteriores:

- dissociação química em alta temperatura;
- umidade do ar;
- combustível evaporando e resfriando a mistura;
- gases residuais quentes do ciclo anterior.

### 4.6 Mecânica dos fluidos

O ar não “entra porque o pistão desceu”. Ele escoa por diferença de pressão, inércia e ondas.

Modelaremos:

- escoamento compressível pelas válvulas e borboletas, com regularização suave perto de `P₂/P₁ → 1`, onde a derivada da equação isentrópica de orifício diverge e faria até o teste tanque → válvula → tanque oscilar;
- estrangulamento sônico quando a válvula vira o gargalo;
- coeficiente de descarga das válvulas;
- perdas de carga em filtros, tubos e intercooler;
- pulsos e ondas de pressão nos coletores;
- corredores curtos e rígidos entre cada borboleta individual e sua válvula, integrados no mesmo subpasso angular do cilindro;
- separação física dos bancos de escape: cilindros 1–2–3 para um turbo e 4–5–6 para o outro;
- duas válvulas de recirculação para evitar surge ao fechar as borboletas sob boost;
- contrapressão e energia disponível para as turbinas;
- tubos 1D dimensionados pela condição CFL real do gás quente, não por frequência arbitrária.

A equação de Bernoulli servirá como intuição inicial, mas não basta: o escoamento real é compressível, pulsante, viscoso e turbulento.

### 4.7 Combustão e química

A reação ideal da gasolina com ar define a mistura estequiométrica, mas a combustão real depende de:

- turbulência;
- tamanho e forma da câmara;
- posição da vela;
- velocidade da chama;
- temperatura e pressão;
- λ;
- gases residuais;
- evaporação e mistura do combustível;
- avanço de ignição.

Começaremos com modelo de zona única, liberação de calor de Wiebe e perda de calor por Woschni. Depois passaremos para modelo de duas zonas — queimado e não queimado — e, mais tarde, velocidade de chama, detonação, pré-ignição e emissões.

### 4.8 Turbocompressores

Cada turbo é uma máquina de energia:

```text
potência da turbina - perdas = potência do compressor + aceleração do rotor
```

Precisaremos de mapas de compressor e turbina relacionando:

- vazão corrigida;
- razão de pressão;
- rotação;
- eficiência;
- limite de surge;
- limite de choke;
- temperatura de saída.

É aqui que surgem turbo lag, boost, contrapressão, aquecimento do ar e a importância do intercooler. Os mapas terão extrapolação fisicamente limitada para partida, marcha lenta, vácuo e razão de pressão ≤ 1, e os turbos N1 de aço/rolamentados serão parametrizados separadamente dos cerâmicos padrão.

### 4.9 Transferência de calor

Três mecanismos:

- **condução:** calor atravessando pistão, cabeçote e bloco;
- **convecção:** gases quentes aquecendo paredes, óleo e líquido de arrefecimento removendo calor;
- **radiação:** principalmente escape, turbos e superfícies muito quentes.

Sem isso, o motor nunca aquece, nunca superaquece e a detonação fica fisicamente incompleta.

### 4.10 Atrito e lubrificação

O atrito não será um número mágico. Ele virá de:

- anéis contra cilindro;
- saias dos pistões;
- mancais principais e de biela;
- comando de válvulas e tuchos;
- bomba de óleo e bomba d'água;
- correias e acessórios;
- vedadores;
- bombeamento de ar pelo motor.

Em camada avançada, usaremos a equação de Reynolds para o filme de óleo: pressão hidrodinâmica, viscosidade, folga, carga e velocidade determinam se as peças flutuam ou se tocam.

### 4.11 Materiais e resistência

Para saber se o motor sobrevive ao boost:

- tensão e deformação;
- expansão térmica;
- fadiga;
- pressão máxima admissível;
- força nos parafusos do cabeçote;
- flexão e torção do virabrequim;
- vibração torsional;
- temperatura e resistência de pistões, válvulas e turbos.

O bloco N1 e os internos reforçados entram aqui: eles não criam potência sozinhos, mas elevam o limite antes da falha.

### 4.12 Acústica

O som será consequência dos pulsos de pressão, não um arquivo de áudio disfarçado.

Modelaremos:

- frequência de ignição;
- pulsos de admissão das seis borboletas;
- pulsos de escape;
- ressonâncias dos coletores;
- turbos filtrando e adicionando ruído;
- abafadores como filtros acústicos;
- propagação até o ouvinte.

A 8.000 rpm, um seis em linha quatro tempos produz três combustões por volta: frequência fundamental de ignição de aproximadamente 400 Hz, com harmônicos acima disso. A física lenta fornecerá eventos/parâmetros dos pulsos; a forma de onda será sintetizada por modelo acústico bandlimited a 48 kHz, sem interpolar pressão bruta amostrada a poucos kHz como se fosse áudio.

### 4.13 Eletricidade e controle

A ECU fecha o ciclo:

- sensores de rotação, fase, pressão, temperatura, oxigênio e detonação;
- injetores e tempo de abertura;
- bobinas e energia da faísca;
- controle de marcha lenta pela válvula AAC/IAC, com borboletas por cabo e sensor de posição;
- controle de boost e wastegates;
- enriquecimento e atraso de ignição por proteção;
- corte de combustível/ignição no limitador.

## 5. Ordem de construção

O roteiro canônico é o **E0–E8 de `AMBIENTE.md`**. Este documento define a física que entra em cada etapa, sem criar uma segunda numeração concorrente:

- **E0–E2:** casca mínima, relógio determinístico, estado plano, componentes/portas e testes de conservação;
- **E3:** bancada mecânica com `J(θ)`, embreagem, caixa, relação final e dinamômetro;
- **E4:** um cilindro headless, zona única, Wiebe, Woschni, pseudoespécies e `c_p(T)`;
- **E5:** seis cilindros aspirado, ITBs por cabo, AAC/IAC, bancos de escape separados e telemetria 2D;
- **E6:** turbos, intercooler, wastegates, BOVs de recirculação e extrapolação de mapas;
- **E7:** áudio bandlimited e refinamento visual 3D;
- **E8:** validação contra referências declaradas e cenários de aprendizagem.

Carro completo — ATTESA E-TS, pneus, massa e aceleração — fica fora do E0–E8 e só entra depois, como uma fase futura separada.

## 6. Regra de ouro

Cada nova camada precisa responder:

1. Qual lei física entrou?
2. Qual hipótese simplificadora continua existindo?
3. Qual comportamento real ela explica?
4. Como vamos testar se está errada?

Se não conseguirmos responder, ainda não entendemos a camada — só colocamos um número bonito na tela.
