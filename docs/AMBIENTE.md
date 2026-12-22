# Ambiente de Simulação — RB26 Lab

## Decisão principal

Sim: antes de montar o RB26DETT peça por peça, construiremos uma **engine de simulação própria**, parecida com uma game engine, mas especializada em motores.

Ela não será apenas um visualizador 3D com animações prontas. O motor visual será consequência do estado físico calculado: se o pistão aparece em determinada posição, é porque o virabrequim realmente chegou àquele ângulo na simulação; se o turbo gira, é porque recebeu energia dos gases; se a rotação cai numa troca de marcha, é porque embreagem, relação de marcha e carga impuseram esse torque.

Escopo inicial:

- somente o motor RB26DETT N1;
- embreagem e caixa de marchas como fronteira mecânica;
- dinamômetro virtual como carga;
- comandos de partida, acelerador, embreagem e troca de marcha;
- renderização 3D em tempo real;
- som sintetizado a partir dos pulsos físicos;
- telemetria e gráficos sincronizados;
- nenhum carro, pneu, estrada, ATTESA ou aerodinâmica nesta fase.

## Tecnologia proposta

Aplicativo nativo para Windows, pensado para o PC de Vinícius (i5-10400, RX 6600, 16 GB RAM):

- **Rust** para o núcleo de simulação e aplicativo;
- **wgpu** para renderização 3D acelerada por GPU;
- **winit** para janela, teclado, mouse e controle;
- **egui** para painéis, gráficos e inspetor de parâmetros;
- **cpal** para áudio de baixa latência;
- **glTF** para modelos 3D detalhados quando sairmos das peças procedurais;
- **TOML/JSON** para definir motores, curvas, mapas e cenários sem recompilar tudo.

Motivo: física em tempo real precisa de desempenho previsível, sem pausas de coletor de lixo, e áudio precisa de latência baixa. Unity/Unreal dariam renderização pronta, mas esconderiam justamente a parte que queremos aprender e controlar. A física de colisão de uma game engine comum também não resolve termodinâmica, combustão, turbos ou acústica de escape.

## Arquitetura geral

```text
Teclado / controle / pedais
            │
            ▼
     Sistema de entrada
            │ comandos com timestamp
            ▼
┌──────────────────────────────────────────────┐
│ Núcleo de simulação determinístico           │
│                                              │
│  Mecânica ─ Termodinâmica ─ Fluidos          │
│      │            │             │            │
│  Combustão ─ Turbos ─ Calor/Atrito ─ ECU     │
│      │                                       │
│  Embreagem ─ Caixa de marchas ─ Dinamômetro  │
└──────────────────────────────────────────────┘
            │ snapshots do estado físico
      ┌─────┴───────────────┐
      ▼                     ▼
Renderizador 3D        Síntese de áudio
      │                     │
      └─────┬───────────────┘
            ▼
 Telemetria, gráficos e interface
```

A regra mais importante: **renderização e áudio leem a física; eles nunca mandam na física**.

## 1. Núcleo de simulação

### Tempo fixo e determinístico

A física não avançará “um pouquinho por frame”, porque isso faria o resultado depender do FPS.

Usaremos:

- relógio físico próprio;
- passo de sincronização principal de 0,25 ms (4.000 Hz), com subpassos acoplados menores onde a física exigir;
- acumulador de tempo: se o renderizador atrasar, a física executa vários passos até alcançar o tempo real;
- limite de dívida temporal para evitar espiral de morte;
- câmera lenta alterando a escala do tempo, não as equações;
- pausa e avanço passo a passo por tempo ou por grau de virabrequim;
- mesma entrada + mesmo estado inicial = mesmo resultado.

Em alta rotação, alguns subsistemas usarão subpassos menores. A 8.000 rpm, o virabrequim gira 48° por milissegundo; para resolver combustão a cada 0,5°, precisamos de subpassos de aproximadamente 10,4 microssegundos (~96 kHz). Isso não significa rodar o mundo inteiro a 96 kHz, mas também não podemos congelar os coletores por 0,25 ms: isso seria travar a pressão por 12° de virabrequim justamente durante blowdown, cruzamento de válvulas e enchimento dos pequenos corredores depois das seis borboletas individuais.

Portanto, o caminho rápido do gás será integrado no mesmo subpasso angular:

```text
plenum → borboleta individual → corredor pós-borboleta → válvula
       → cilindro → válvula de escape → coletor do banco
       → bocal da turbina / wastegate
```

Os coletores dos bancos 1–2–3 e 4–5–6, os bocais das turbinas e as wastegates também pertencem ao caminho rápido: durante o blowdown, a pressão sobe em poucos graus de virabrequim. A rotação de cada rotor pode ficar congelada durante um intervalo de sincronização de 0,25 ms, mas massa, espécies, energia e impulso de torque serão acumulados subpasso a subpasso e entregues ao rotor/downpipe sem perda.

Volumes maiores e mais lentos podem sincronizar a 4 kHz, desde que a fronteira troque **fluxos conservativos acumulados** — massa por espécie, energia transportada por entalpia de quem doa o gás e, quando aplicável, momento angular integrados no intervalo — em vez de reutilizar pressão ou vazão instantânea congelada. Nunca haverá troca explícita em que o cilindro perde massa/energia que o coletor não recebe, ou vice-versa.

Os corredores pós-borboleta têm volume pequeno. Como `dP/dt` cresce com `1/V`, eles formam um sistema rígido (stiff): acoplamento explícito frouxo a 4 kHz pode oscilar ou explodir em NaN. A solução inicial é subpasso angular acoplado; se ainda houver rigidez, usaremos integração semi-implícita/implícita local para pressão e vazões das válvulas.

Para tubos 1D, a frequência será calculada pela condição CFL, não escolhida por chute. Em escape a 1.000–1.100 K, a velocidade do som fica em torno de 618–648 m/s; somando velocidade do gás de 150–250 m/s, a propagação efetiva pode chegar a aproximadamente 770–900 m/s. Com células de 1–2 cm, isso exige dezenas de kHz. Células de 8–18 cm a 5–10 kHz seriam grosseiras demais para coletores curtos. Se o custo ficar alto, as alternativas honestas são: reduzir o trecho 1D, usar método das características, solver implícito ou aceitar explicitamente menor resolução espacial.

### Escalonador multirritmo

| Subsistema | Frequência inicial | Motivo |
|---|---:|---|
| Entrada do jogador | eventos carimbados por tick; cadência real do `winit`/controle, tipicamente 60–144 Hz na E0 | sem prometer 1.000 Hz sem thread dedicada de raw input |
| Virabrequim + cilindros + corredores pós-borboleta + coletores/bocais/wastegates | subpassos rápidos limitados por ângulo e pela rigidez dos fluidos | feedback de torque sem defasagem e volumes pequenos/rígidos |
| Volumes grandes 0D (plenum, intercooler, escape final) | 4.000 Hz com fluxos acumulados | recebem/devolvem massa e energia conservativamente |
| Tubos 1D futuros | conforme CFL; tipicamente 40.000–100.000 Hz para Δx de 1–2 cm em escape quente | ondas de pressão sem células grosseiras demais |
| Rotores dos turbos | sincronização a 4.000 Hz, recebendo impulsos acumulados de turbina, compressor e atrito do eixo | inércia filtra pulsos muito rápidos |
| Carga/rolo `ω_carga` | mesmo subpasso rápido do virabrequim | embreagem Travada vira um corpo rígido único, sem fronteira artificial a 4 kHz |
| ECU | 200–1.000 Hz | sensores, injeção, ignição e boost |
| Temperatura do bloco/óleo | 20–100 Hz | muda devagar |
| Telemetria | 60–240 Hz | gráficos sem pesar na física |
| Renderização | 60–144 Hz | conforme monitor/GPU |
| Áudio | 48.000 Hz | amostras de som |

O subpasso rápido não será definido só por ângulo. A regra será:

```text
Δt_permitido = min(Δt_máx_fluido, Δθ_máx / max(|ω|, ω_mín))
N_subpassos  = ceil(Δt_sincronização / Δt_permitido)
Δt_sub       = Δt_sincronização / N_subpassos
```

Assim, a 8.000 rpm o limite angular domina; na partida, parado ou recuando num stall, o limite de estabilidade dos fluidos continua valendo e não há divisão por zero nem passo negativo. O escalar `(θ, ω)` do virabrequim será integrado junto do caminho rápido, porque custa pouco e evita defasagem entre pressão no cilindro e torque.

### Integradores numéricos e contrato dos componentes

Misturar integradores só funciona se todos enxergarem o mesmo estado. Nada de componente-caixa-preta mutando estado interno escondido enquanto outro tenta fazer RK4.

O contrato inicial será:

```text
derivadas(estado_global, entradas, tempo) -> derivadas + fluxos nas portas
```

- o estado contínuo vive em vetores planos, indexados por IDs estáveis;
- componentes leem uma visão imutável do estado e escrevem derivadas/fluxos em buffers separados;
- RK4 só será usado onde conseguirmos avaliar `k1`, `k2`, `k3` e `k4` sobre o mesmo vetor acoplado;
- subsistemas em frequências diferentes sincronizam por impulsos conservativos acumulados: `∫τ dt`, `∫ṁ_k dt` por espécie e `∫(ṁ·h_upwind) dt`, sempre usando o estado de quem doa o gás para tratar fluxo reverso corretamente;
- atrito e volumes rígidos podem usar passo semi-implícito/implícito local;
- eventos discretos — faísca, injeção, troca de marcha, embreagem travando — terão localização temporal/ angular explícita, sem depender de “cair dentro do frame”;
- verificações contínuas de conservação de massa, energia e momento angular.

Se a simulação explodir numericamente, o ambiente deve detectar NaN/infinito, congelar o estado e mostrar qual subsistema e qual passo quebraram.

### Inércia variável e rotação zero

Com pistões e bielas reais, a inércia efetiva vista pelo virabrequim depende do ângulo, `J(θ)`. A equação não é simplesmente `J·α = τ`; usando energia cinética `T = ½·J(θ)·ω²`, obtemos:

```text
J(θ)·α + ½·(dJ/dθ)·ω² = τ_líquido
```

`J(θ)` incluirá volante, virabrequim, massas alternativas equivalentes e a pequena inércia rotacional própria das bielas. Com essa formulação, `τ_líquido` contém apenas torque de gás, atrito, acessórios e carga externa — **não** um segundo “torque de inércia dos pistões”, que seria dupla contagem.

Também haverá regime explícito de partida/parado. Nenhuma fórmula poderá dividir por `ω` ou rpm sem piso físico e tratamento de limite. Duração de combustão será formulada primariamente em ângulo de virabrequim; coeficientes que dependem de rotação terão comportamento definido em 0 rpm, durante partida e quando o motor morre.

## 2. Modelo de componentes e portas

O motor será montado como um grafo de componentes físicos conectados por portas tipadas. Isso é o equivalente aos atores/componentes de uma game engine, mas para engenharia.

Em Rust, esse grafo **não** será uma teia de objetos com referências cíclicas. O circuito real tem ciclos — escape → turbina → compressor → intercooler → cilindro → escape — e isso brigaria com o borrow checker e destruiria localidade de cache. A implementação usará arena/`Vec` de componentes, IDs inteiros estáveis e lista plana de arestas tipadas. Nada de iterar `HashMap` no loop físico, nada de soma paralela de ponto flutuante com ordem variável e nada de depender de relógio de parede dentro da física. Para replay idêntico entre máquinas, também fixaremos ordem de operações e funções matemáticas críticas. O núcleo físico usará `f64`; `f32` só aparece nos snapshots de renderização/áudio. O tempo físico será derivado de índice inteiro de tick (`tick · Δt`), comandos de replay serão carimbados por tick/subpasso e funções transcendentais do caminho quente usarão implementação determinística travada — preferencialmente `libm` puro, se o benchmark mostrar custo aceitável. Para replay bit a bit entre CPUs, também travaremos uso de `mul_add`/FMA, `target-cpu`, flags de compilação e versão do compilador; tabelas e polinômios próprios são preferíveis quando derem velocidade e previsibilidade ao mesmo tempo.

Tipos de porta:

- **mecânica rotacional:** ângulo, velocidade angular e torque;
- **mecânica linear:** posição, velocidade e força;
- **fluido:** pressão, temperatura, vazão mássica e composição;
- **térmica:** temperatura e fluxo de calor;
- **sinal:** comando ou leitura de sensor;
- **elétrica:** tensão, corrente e energia, quando modelarmos ignição/bateria.

Exemplos de componentes:

```text
Atmosfera → MAF/filtro 1 → compressor 1 ─┐
Atmosfera → MAF/filtro 2 → compressor 2 ─┴→ intercooler → plenum
      → 6 borboletas individuais → corredores curtos → cilindros 1–6

Cilindros 1–2–3 → coletor banco A → turbina 1 ─┐
Cilindros 4–5–6 → coletor banco B → turbina 2 ─┴→ downpipe → escape

Plenum/intercooler → 2 válvulas de recirculação (BOVs)
                   → retorno depois dos MAFs e antes dos compressores
Referência de vácuo pós-borboletas → acionamento das BOVs

Cilindros → pistões → bielas → virabrequim → volante
      → embreagem → caixa Getrag → relação final 3,545:1
      → dinamômetro de rolo / carga de estrada virtual
```

A separação 1–2–3 / 4–5–6 é obrigatória: com a ordem 1-5-3-6-2-4, cada turbina recebe pulsos espaçados de 240°. Misturar os seis cilindros num coletor comum mudaria spool, contrapressão, som e interação entre pulsos. As duas válvulas de recirculação também fazem parte do grafo desde o início; sem elas, fechar as borboletas sob boost joga os compressores em surge e cria pico irreal de pressão. O retorno entra **depois dos MAFs e antes dos compressores**, para o ar já medido não ser contado duas vezes. A linha de referência de vácuo pós-borboletas também será modelada como sinal físico de acionamento. O ar de desvio da AAC/IAC sairá de antes das borboletas, já depois dos MAFs, e desaguará no tubo de equilíbrio pós-borboletas; nada de ar de marcha lenta entrando da atmosfera fora da medição.

Cada componente terá:

- parâmetros físicos;
- estado interno;
- entradas e saídas;
- equações próprias;
- limites e falhas possíveis;
- representação visual opcional;
- canais de telemetria.

Assim, trocar um turbo, comando de válvulas ou intercooler será trocar um componente e seus mapas, não reescrever o simulador.

## 3. Solvers físicos

### Mecânica

- cinemática biela-manivela;
- massas alternativas e rotativas;
- forças de gás e inércia;
- torque instantâneo;
- volante e inércia equivalente;
- atrito;
- embreagem com deslizamento e aquecimento;
- relações de marcha e carga do dinamômetro.

### Termodinâmica e combustão

Modelo inicial fechado para a E4: **zona única 0D + função de Wiebe para fração queimada + correlação de Woschni para perda de calor às paredes**. São modelos semiempíricos calibráveis, não leis fundamentais disfarçadas.

- massa, pressão, temperatura e energia em cada cilindro;
- propriedades dos gases dependentes de temperatura/composição;
- injeção e evaporação;
- liberação de calor por Wiebe, formulada em ângulo de virabrequim;
- perda de calor por Woschni, com proteção em baixa rotação/partida;
- detonação e pré-ignição em camada posterior.

### Fluidos

- volumes 0D para plenum, cilindros e coletores;
- válvulas e borboletas como restrições compressíveis;
- tubos 1D para ondas de pressão;
- intercooler com perda de carga e troca térmica;
- escape com contrapressão e pulsos.

### Turbos

- mapas de compressor e turbina;
- inércia dos rotores;
- eficiência;
- wastegates;
- surge e choke;
- temperatura de saída;
- energia transferida do escape para a admissão;
- extrapolação explícita fora do mapa para partida, marcha lenta, vácuo, vazão quase zero e razão de pressão ≤ 1.

Mapas reais não cobrem toda a operação. Fora da região medida, usaremos extensão fisicamente limitada — eficiência tendendo a valores seguros, vazão e torque contínuos, sem salto nem NaN — e marcaremos na telemetria quando o turbo estiver operando em região extrapolada. Os turbos N1 serão parametrizados separadamente dos cerâmicos padrão: rotores de turbina em aço e rolamentos de esferas no R34 N1/Nür.

### Calor, atrito e lubrificação

- temperaturas de peças, óleo e arrefecimento;
- viscosidade do óleo;
- atrito de anéis, mancais, comando e acessórios;
- filme de óleo em camada avançada.

### ECU e sensores

- pedal → comando das borboletas;
- marcha lenta;
- injeção e ignição;
- controle de boost;
- limitador;
- proteções por temperatura/detonação;
- falhas induzidas para aprendizagem.

## 4. Comandos do usuário

### Acelerador

O pedal será analógico, de 0 a 100%, por teclado, controle ou pedal físico.

No R34, as seis borboletas são acionadas mecanicamente por cabo e a marcha lenta é controlada por válvula bypass AAC/IAC, não por borboleta eletrônica. Modelaremos isso fielmente:

- pedal → cabo/linkage com folga, atrito e mola de retorno → seis borboletas;
- sensor de posição da borboleta para a ECU;
- válvula AAC/IAC e tubo de equilíbrio para ar de marcha lenta com borboletas fechadas;
- ECU controlando injeção, ignição, enriquecimento transitório, corte em desaceleração e limitador — sem inventar um atuador drive-by-wire.

### Embreagem

Pedal analógico separado. A embreagem terá máquina de estados explícita:

```text
Desacoplada ↔ Escorregando ↔ Travada
```

- **Escorregando:** torque limitado pela capacidade do disco e pela diferença de rotação; gera calor.
- **Travada:** motor, volante, caixa, relação final e carga viram um único corpo rígido com inércia equivalente somada. Não tentaremos manter duas rotações iguais com atrito rígido a 4 kHz, porque isso gera jitter numérico.
- **Transição para travada:** troca conservativa de momento angular no instante do acoplamento, com perda de energia contabilizada como calor/impacto.
- **Desacoplamento:** volta a separar os corpos quando o pedal ou o torque exigido ultrapassa a capacidade.

Também entram capacidade máxima de torque, ponto de acoplamento e desgaste/fadiga em camada posterior.

Convenção de relação: `r_total = r_marcha · 3,545`, com `ω_motor = r_total · ω_carga` quando travada. A inércia da carga refletida ao virabrequim é `J_carga / r_total²`; seu momento angular generalizado refletido é `J_carga·ω_carga / r_total`. Para decidir destravar por excesso de torque, calcularemos primeiro `α_travado` do corpo rígido e o torque de vínculo exigido da embreagem; só destrava se ele superar a capacidade, com histerese/banda morta para evitar chattering entre Travada e Escorregando. No estado Travada, `J_carga/r_total²` e o torque resistente refletido entram dentro do subpasso rápido; na prática, `ω_carga` será integrado nesse mesmo subpasso em todos os estados da embreagem. Perdas da transmissão serão torque dissipativo contínuo opondo o movimento — perda de giro viscosa/arrasto mais fração proporcional a `|τ_transmitido|` — em vez de multiplicar torque por `η` e criar salto na inversão aceleração/freio-motor.

### Marchas

Caixa manual de seis marchas do R34, inicialmente com comandos sequenciais para facilitar:

- subir marcha;
- reduzir marcha;
- neutro;
- ré apenas com motor em baixa rotação e embreagem acionada, ou fora do escopo inicial.

Relações iniciais da caixa:

| Marcha | Relação |
|---|---:|
| 1ª | 3,827 |
| 2ª | 2,360 |
| 3ª | 1,685 |
| 4ª | 1,312 |
| 5ª | 1,000 |
| 6ª | 0,793 |

A relação final do diferencial do R34 GT-R, **3,545:1**, entra explicitamente depois da caixa. Sem ela, a velocidade de saída erraria por 3,545× e a inércia refletida ao virabrequim por aproximadamente 12,6×.

Como não haverá carro, a saída do conjunto ligará a um **dinamômetro de rolo virtual**. Ele terá dois modos:

1. **Dinamômetro de bancada:** inércia e torque de freio configuráveis, para medir curva do motor.
2. **Carga de estrada equivalente:** inércia equivalente do veículo refletida pela relação total e torque resistente com arrasto assinado proporcional a `ω_rolo·|ω_rolo|`, para que uma puxada em 3ª marcha dure e carregue o motor como uma acelerada real, mesmo sem carroceria/pneus. Em neutro, o rolo mantém sua própria rotação desacoplada e desacelera só pelas perdas dele.

A marcha muda:

- torque refletido ao motor;
- inércia equivalente;
- velocidade do eixo de saída;
- queda de rotação ao acoplar a embreagem;
- carga durante aceleração.

Isso permite acelerar, trocar de marcha e sentir o motor cair/subir de giro sem simular o Skyline inteiro.

Troca sem embreagem não será um salto discreto gratuito. O modelo inicial terá sincronizador com capacidade finita de atrito: se a diferença de rotação e o torque transmitido estiverem dentro do limite, ele equaliza e engata com perda de energia contabilizada; se não estiverem, o engate é bloqueado/recusado e gera ruído/desgaste em camada posterior. A transmissão também terá eficiência dependente de marcha, torque, rotação e sentido do fluxo de potência, para não confundir potência no volante com potência no rolo.

### Outros comandos

- ignição/partida;
- câmera lenta;
- pausa e passo único;
- câmera orbital e cortes;
- modo raio-X/corte;
- explosão das peças;
- reiniciar cenário;
- salvar replay e telemetria.

## 5. Renderização em tempo real

O renderizador receberá snapshots físicos e interpolará entre eles para movimento suave, mesmo que física e tela rodem em frequências diferentes.

Primeira versão visual:

- bloco, cabeçote e cárter simplificados;
- seis pistões, bielas e virabrequim animados pelo estado físico;
- válvulas e comandos;
- seis borboletas;
- coletores, intercooler e dois turbos;
- volante, embreagem e caixa esquemática;
- dinamômetro virtual.

Modos de visualização:

- **normal:** motor montado;
- **corte:** plano de corte atravessando bloco/cabeçote;
- **raio-X:** carcaças transparentes;
- **explodido:** peças separadas para aprendizagem;
- **pressão:** cor dos gases por pressão;
- **temperatura:** mapa térmico das peças e gases;
- **fluxo:** partículas seguindo vazão de admissão/escape;
- **forças:** vetores em pistões, bielas e mancais.

Importante: partículas e cores serão visualização dos dados físicos, não a própria simulação molecular.

## 6. Áudio físico e threads

O som não virá de um loop de RB26. Mas também não vamos simplesmente interpolar pressão amostrada a 4 kHz para 48 kHz: isso limitaria o sinal a 2 kHz de Nyquist, apagaria harmônicos acima da quinta harmônica da ignição a 8.000 rpm e geraria aliasing.

A arquitetura correta separa excitação e síntese:

1. a física fornece eventos e parâmetros dos pulsos — instante, amplitude, duração, pressão, vazão, rotação dos turbos e estado das válvulas;
2. um modelo acústico bandlimited roda a **48 kHz**;
3. tubos e abafadores atuam como waveguides/filtros digitais;
4. admissão, turbos e ruído mecânico entram como fontes sintetizadas parametrizadas pela física;
5. quando necessário, o trecho final de escape pode ser supersampleado, mas a rede 0D lenta nunca será tratada como forma de onda de áudio pronta.

Assim, mudar coletor, escape, boost ou ordem de ignição muda o som porque muda a excitação física, sem fingir que 4 kHz de pressão bruta contêm todo o espectro audível.

### Comunicação entre threads

```text
Thread de física
  ├─ triple buffer de snapshots → thread de renderização/interface
  └─ ring buffer SPSC lock-free → thread/callback de áudio
```

- renderização nunca bloqueia a física;
- callback de áudio nunca aloca memória, nunca trava mutex e nunca chama a física;
- comandos de entrada entram por fila com timestamp;
- telemetria usa buffer separado e pode descartar amostras visuais, nunca passos físicos;
- pausa: fade-out curto para silêncio, sem underrun/estalo;
- câmera lenta: re-síntese/pitch conforme a escala de tempo, não repetição de amostras;
- retomada: fade-in sincronizado ao estado físico;
- deriva entre relógio da CPU e cristal da placa de som: como o callback sintetiza a partir de eventos/parâmetros, corrigir com PLL simples sobre o nível/watermark do buffer, ajustando levemente a taxa de avanço/consumo do tempo físico no sintetizador — não “reamostrando” PCM pronto;
- câmera lenta extrema: abaixo de uma escala mínima audível, o som faz fade para silêncio ou muda para síntese granular explícita, em vez de virar pitch subsônico.

No Windows, WASAPI compartilhado via `cpal` pode impor latência da ordem de 10–20 ms ou mais, dependendo de driver e buffer. A meta honesta é medir e expor essa latência; modo exclusivo ou buffer menor só entram se forem estáveis no PC de Vinícius.

## 7. Interface e aprendizagem

A tela principal terá:

- motor 3D no centro;
- conta-giros, boost, λ/AFR, temperaturas e marcha;
- pedal, embreagem e carga do dinamômetro;
- gráficos de torque/potência;
- diagrama P–V de um cilindro selecionado;
- pressão nos coletores;
- estado dos turbos;
- inspetor da peça clicada;
- explicação contextual: “o que está acontecendo agora e por quê”.

Também haverá cenários guiados:

- partida fria;
- marcha lenta;
- aceleração em neutro;
- puxada em 3ª marcha;
- troca de marcha com e sem embreagem;
- turbo lag;
- avanço excessivo e detonação;
- mistura pobre/rica;
- superaquecimento.

## 8. Estrutura de arquivos proposta

```text
motor-digital/
├─ crates/
│  ├─ sim-core/        # tempo, estado, escalonador e componentes
│  ├─ physics/         # mecânica, termo, fluidos, combustão, turbos
│  ├─ engine-rb26/     # montagem e parâmetros do RB26DETT
│  ├─ renderer/        # wgpu, cena, materiais e câmeras
│  ├─ audio/           # síntese e mixagem
│  ├─ input/           # teclado, controle e pedais
│  └─ app/             # janela, interface e telemetria
├─ assets/
│  ├─ models/
│  ├─ materials/
│  └─ data/
│     ├─ rb26.toml
│     ├─ turbo-maps/
│     └─ scenarios/
└─ tests/
   ├─ conservation/
   ├─ determinism/
   └─ reference-runs/
```

## 9. Ordem de construção do ambiente

### E0 — Casca mínima da engine

Janela, loop principal, entrada, câmera simples, interface egui e medidor de desempenho. Apenas um cubo/cilindro girando; nada de corte, raio-X, partículas ou modelo detalhado ainda.

**Pronto quando:** abre no Windows, renderiza uma cena 3D simples a 60 FPS e aceita acelerador/marchas como comandos.

### E1 — Relógio e estado físico

Passo fixo, acumulador, pausa, câmera lenta, snapshots e interpolação.

**Pronto quando:** um pêndulo ou virabrequim simples gira igual a 30, 60 e 144 FPS.

### E2 — Grafo de componentes

Portas mecânicas, fluidas, térmicas e de sinal; inspetor de componentes.

**Pronto quando:** conseguimos ligar tanque → válvula → tanque e ver massa/pressão se conservarem.

### E3 — Bancada mecânica

Virabrequim, pistão, biela, volante, embreagem, caixa e dinamômetro, ainda sem combustão.

**Pronto quando:** dá para girar com motor de partida, trocar marchas e ver inércia/carga afetando a rotação.

### E4 — Um cilindro termodinâmico, headless primeiro

Cilindro do RB26 com corredor pós-borboleta acoplado no subpasso angular, modelo de zona única, Wiebe, Woschni e diagrama P–V em gráfico 2D. Sem depender do renderizador 3D.

**Pronto quando:** ele produz torque pulsante, não explode com volumes pequenos e os balanços de massa/energia fecham dentro da tolerância.

### E5 — Seis cilindros aspirado, gráficos 2D primeiro

RB26 completo sem boost, com seis borboletas, corredores acoplados, ordem de ignição e bancos de escape separados, ainda validado principalmente por telemetria 2D.

**Pronto quando:** acelera em neutro, mantém marcha lenta e faz puxadas no dinamômetro sem violar conservação.

### E6 — Turbos, BOVs e intercooler, gráficos 2D primeiro

Dois turbos em paralelo alimentados pelos bancos 1–2–3 e 4–5–6, wastegates, válvulas de recirculação, boost, temperatura do ar e extrapolação segura dos mapas.

**Pronto quando:** aparece turbo lag fisicamente, sem script de “boost por rpm”, e fechar o acelerador sob boost não gera surge/pressão absurdos.

### E7 — Áudio e refinamento visual

Som por pulsos, corte/raio-X, mapa térmico, fluxo e modelo 3D melhor.

**Pronto quando:** trocar escape/coletor altera som e desempenho de forma coerente.

### E8 — Validação e cenários

Comparação com curvas reais, testes automatizados, replays e lições guiadas. Cada referência precisa declarar: combustível e octanagem, boost de fábrica medido, temperatura/pressão ambiente, correção atmosférica, se a curva é no volante ou na roda, relação usada e se os turbos são N1 de aço/rolamentados ou cerâmicos padrão. Sem isso, “bateu 280 PS” não valida quase nada.

## 10. Orçamento de desempenho

Meta inicial no PC de Vinícius:

- renderização: 60 FPS estáveis;
- física: menos de 4 ms por frame em média;
- renderização GPU: menos de 8 ms por frame;
- áudio: buffer pequeno e estável, sem estalos; latência real medida no WASAPI, sem prometer menos de um frame se o backend não entregar;
- entrada → resposta visual: abaixo de um frame sempre que possível;
- câmera lenta sem alterar o resultado físico final;
- benchmark obrigatório em build `--release`: a 8.000 rpm e 60 FPS são cerca de 1.600 subpassos de 0,5° por frame; com meta de 4 ms de física, restam só ~2,5 µs por subpasso para seis cilindros, corredores, bancos, válvulas, borboletas e bocais. Tabelas determinísticas pré-calculadas e polinômios baratos entram onde `pow`/`exp` pesarem.

## 11. O que não faremos

- não usaremos animação pré-gravada como se fosse física;
- não colocaremos potência como função pronta de rpm;
- não faremos boost aparecer por tabela sem energia do escape;
- não usaremos som em loop como substituto dos pulsos;
- não misturaremos carroceria/pneus antes de o motor estar validado;
- não chamaremos modelo empírico de “lei da física” sem dizer que é calibração.
