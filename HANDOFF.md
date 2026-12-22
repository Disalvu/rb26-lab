# Handoff — áudio e limitador

Projeto: RB26 Lab, simulador físico do RB26DETT N1 (R34 GT-R V-Spec II Nür) em Rust.

## O que foi corrigido

1. **Giro infinito em neutro.** A causa não era só o limitador: com o pedal solto, o motor subia sozinho até o corte. A pressão pós-borboleta não dependia da rotação e o atrito estava baixo. Agora a borboleta é um orifício compressível com estrangulamento sônico, e a AAC/IAC é um controle PI.
2. **Limitador.** Corta a 8.000 rpm e religa a 7.900 (`engine.rs`). A faísca é decidida uma vez por ciclo; antes, religar a ignição queimava a carga inteira fora de hora.
3. **BOV.** Nunca abria pelo teclado (exigia queda de 30% do pedal em 0,25 ms). Agora abre por vácuo pós-borboleta.
4. **Som.** Refeito: vazão das válvulas a 48 kHz → guias de onda do escape (`acoustics.rs`). Loops e IR não são mais usados pelo app.

## Arquivos-chave

- `crates/sim-core/src/engine.rs` — motor completo, limitador, marcha lenta e testes
- `crates/sim-core/src/acoustics.rs` — escape, admissão, turbo, BOV e ouvinte
- `crates/sim-core/src/thermo.rs` — cilindro 0D a 48 kHz
- `crates/app/src/simulation.rs` — thread da física
- `crates/app/src/audio.rs` — saída cpal

- `crates/app/src/engine_model.rs` — peças 3D e pose a partir da física; `mesh.rs` gera as malhas
- `crates/app/src/scene.rs` / `scene.wgsl` — câmera, corte, raio-X e materiais
- `crates/app/src/pad.rs` — XInput, DualSense por HID e gatilhos adaptativos

## Ajustar o timbre

Tudo em `EngineSound::default()`: comprimentos, diâmetros e perdas de cada trecho. Mais aberto: suba o ganho (0,82) e o corte (6.500 Hz) do abafador. Mais grave: alongue `line[2]`. Confira com o exemplo `render_wav`.

## Pendências

- Testar os gatilhos num DualSense real (o formato dos relatórios só foi conferido por teste automático).
- Validar de ouvido no PC e ajustar o escape ao gosto do dono.
- Turbo enche tarde (E8: mapas reais).
- O acoplamento escape→cilindro ainda é só pela pressão média do banco.
