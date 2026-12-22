# RB26 Lab — Motor Digital

Projeto de simulação física em tempo real do motor Nissan RB26DETT N1 do Skyline GT-R R34 V-Spec II Nür, sem simular o carro inteiro.

## Pasta oficial de trabalho

`D:\Motor`

Tudo que for feito neste projeto deve ser criado e atualizado aqui.

## Documentos

- `docs/AMBIENTE.md` — arquitetura da engine de simulação, renderização, áudio, comandos e roteiro E0–E8.
- `docs/FISICA.md` — leis físicas, modelos, convenções, parâmetros e lacunas do RB26DETT.
- `docs/REVISAO.md` — adjudicação das revisões externas do Gemini: o que foi aceito, o que foi aceito com nuance e o que não foi aceito sem prova.

## Estado atual

E0 enxuta criada e validada no PC em 2026-12-22: workspace Rust com `sim-core` determinístico e app `rb26-lab` usando eframe/egui + wgpu, comandos de acelerador/embreagem/marchas, cena mínima com triângulo colorido girando pelo ângulo do estado e telemetria de frame/tick.

E1 implementada e validada no PC em 2026-12-22: `FixedClock` de passo fixo com acumulador, alpha de interpolação, contabilidade de tempo descartado e snapshots anterior/atual; o renderizador desenha o snapshot interpolado, separado do estado mutável da física.

E2 implementada e validada no PC em 2026-12-22: grafo em arena com IDs estáveis, portas mecânicas/de fluido/térmicas/de sinal, estado plano `f64`, derivadas acumuladas e fluxo conservativo testado. O esqueleto RB26 já monta virabrequim, plenum, seis borboletas, seis cilindros, coletores 1-2-3/4-5-6, dois turbos, embreagem, caixa e dinamômetro — ainda sem dinâmica dos componentes.

E3 implementada e validada no PC em 2026-12-22 (14 testes passando): bancada mecânica sem combustão — cinemática biela-manivela 86,0 × 73,7 mm com biela de 121,5 mm, seis cilindros nas fases da ordem 1-5-3-6-2-4, inércia variável J(θ) com o termo ½·dJ/dθ·ω², teste de balanceamento do seis em linha, atrito Coulomb+viscoso, embreagem Desacoplada/Escorregando/Travada, caixa com relação final 3,545:1 e rolo do dinamômetro com arrasto assinado. O acelerador comanda temporariamente um motor elétrico de bancada; a combustão entra na E4. Massas e inércias são estimativas rotuladas em `crates/sim-core/src/mechanics.rs`.

E4 implementada e validada no PC em 2026-12-22 (17 testes passando; laço P–V com pico de 41,8 bar e IMEP de 11,29 bar a 63% de acelerador): um cilindro termodinâmico 0D (428 cm³, compressão 8,5:1) com volume pela cinemática real, corredor pós-borboleta acoplado no mesmo subpasso, fluxos por orifício regularizado com entalpia upwind, combustão de Wiebe (faísca a 15° APMS, duração 55°), perda de calor estilo Woschni, pseudoespécies com cp(T), torque do gás acoplado à bancada mecânica e diagrama P–V ao vivo. λ fixo em 1 e coeficientes de válvula/parede são estimativas rotuladas em `crates/sim-core/src/thermo.rs`.

E5 implementada e validada rodando no PC em 2026-12-22 (18 testes passando): seis cilindros termodinâmicos nas fases da ordem 1-5-3-6-2-4, torque do gás somado no virabrequim, marcha lenta por abertura mínima AAC/IAC (~950 rpm), bancos de escape 1-2-3/4-5-6 com contrapressão própria e telemetria de torque médio, potência indicada e IMEP médio. A bancada elétrica saiu; restou só o motor de arranque abaixo de 500 rpm. Ainda aspirado — turbos, BOVs e intercooler entram na E6.

E6 implementada e validada rodando no PC em 2026-12-22 (boost de 0,53 bar a 46% de acelerador, eixos a ~107 mil rpm, pico de 60,9 bar): dois turbos em paralelo (um por banco) com inércia de eixo e lag, compressor por razão de pressão, wastegates limitando o boost alvo de 0,85 bar (estimativa a confirmar), BOVs de recirculação ao fechar a borboleta, intercooler removendo ~72% do aquecimento da compressão, boost acoplado à admissão dos seis cilindros e contrapressão de escape crescente com o boost. Mapas reais de compressor/turbina entram na calibração da E8.

E7 implementada: visual em corte dos seis cilindros acima do diagrama P–V e som nascido da física. A vazão de cada válvula de escape é calculada a 48 kHz pelo cilindro termodinâmico e percorre guias de onda com a topologia do carro (seis primários, dois coletores, duas turbinas, downpipes, ressonador, abafador e ponteira). Não há gravação nem oscilador no som do escape. A física roda em thread própria, cadenciada pela placa de som. Geometria do escape, atrito e volume dos corredores são estimativas rotuladas no código.

Limitador: corta injeção e faísca a 8.000 rpm e religa a 7.900 rpm. Com pedal solto, a AAC/IAC segura ~950 rpm.

Vista 3D implementada: motor completo desenhado em tempo real a partir do estado da física (virabrequim, bielas, pistões, comandos, válvulas com o levantamento simulado, correia, turbos, borboletas, volante e embreagem). Três modos: fechado, cortado (ao longo ou atravessado, com posição ajustável) e raio-X. O gás no cilindro muda de cor com temperatura, pressão e queima. Cinemática, fases e levantamento são os da simulação; a forma das carcaças é aproximação visual, não desenho Nissan.

Pendência conhecida: o turbo da E6 enche tarde (0,49 bar a 7.500 rpm em 4ª, contra o alvo de 0,85). Os mapas reais entram na E8.

## Ouvir sem abrir o app

```powershell
cargo run --release -p sim-core --example render_wav -- rb26.wav
```

## Como rodar

Depois de instalar o Rust pelo `rustup` e abrir um terminal novo:

```powershell
cd D:\Motor
cargo run --release -p rb26-lab
```

### Teclado

`W/S` acelerador, `C` embreagem, `Q/E` marchas, `N` neutro, `I` ignição, `Espaço` pausa, `V` fechado/cortado/raio-X, `X` direção do corte, `R` recentra a câmera. Mouse: arrastar gira, botão direito move, roda aproxima.

### Controle (DualSense / DS4Windows)

`R2` acelerador, `L2` embreagem, `R1/L1` marchas, círculo neutro, triângulo vista, quadrado ignição, `Options` pausa, analógico direito câmera, direcional zoom.

- **Entrada:** controle virtual do DS4Windows em modo Xbox 360 (XInput) ou, sem ele, o DualSense direto por USB/Bluetooth.
- **Gatilhos adaptativos:** vão sempre direto ao DualSense físico. R2 tem peso de mola e trepida no limitador; L2 endurece até o ponto de acoplamento e trepida com a embreagem patinando.
- **Com DS4Windows aberto:** desligue "Hide DS4 Controller" e, se usar HidHide, libere o `rb26-lab.exe`. Se o controle estiver escondido, o painel mostra "DualSense não encontrado" ou "bloqueado", e a entrada continua funcionando sem os efeitos.
