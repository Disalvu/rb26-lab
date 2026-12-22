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

E7 implementada: visual em corte dos seis cilindros (pistões, bielas, pinos do virabrequim e cor do gás por pressão) acima do diagrama P–V, e áudio sintetizado via cpal a partir da frequência de ignição (3 pulsos por volta), com harmônicos, assobio dos turbos e ruído da BOV; o tom acompanha a escala de tempo.

## Como rodar

Depois de instalar o Rust pelo `rustup` e abrir um terminal novo:

```powershell
cd D:\Motor
cargo run --release -p rb26-lab
```

Controles: `W/S` acelerador, `C` embreagem, `Q/E` marchas, `N` neutro, `Espaço` pausa.
