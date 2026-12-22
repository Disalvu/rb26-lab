# Handoff — arrumar o áudio e o limitador

Projeto: RB26 Lab, simulador físico do RB26DETT N1 (R34 GT-R V-Spec II Nür) em Rust (eframe/egui/wgpu/cpal/hound). Etapas E0–E6 validadas; E7 (áudio+visual) com problema.

## Problemas relatados pelo dono

1. Som horrível em todas as tentativas: oscilador/harmônicos (videogame), pulsos+ressonadores, loops de Supra 2JZ CC0 costurados por rpm ("helicóptero"), convolução esparsa com IR do Engine Simulator (minimal_muffling_01.wav em assets/sounds/exhaust_ir.wav).
2. Motor acelera "infinitamente" em neutro; limitador de 8.000 rpm foi adicionado (corte de ignição em crates/app/src/main.rs advance_physics + heat_release zerado sem ignição em thermo.rs), mas o dono ainda relatou giro infinito antes da última correção — confirmar.

## O que o dono quer

- Som que nasça da física simulada (pulsos de abertura de válvula de escape na ordem 1-5-3-6-2-4, força por carga/boost/torque do gás), não oscilador eletrônico.
- Fidelidade máxima possível; aceitou híbrido com gravações reais.
- Limitador de giro funcional a ~8.000 rpm.

## Arquivos-chave

- crates/app/src/main.rs — áudio (start_audio, load_engine_samples, load_exhaust_ir), UI, loop físico
- crates/sim-core/src/thermo.rs — cilindro 0D Wiebe/Woschni
- crates/sim-core/src/mechanics.rs — bancada, embreagem, caixa, dinamômetro
- crates/sim-core/src/turbo.rs — turbos/wastegate/BOV
- docs/AMBIENTE.md, docs/FISICA.md, docs/REVISAO.md — arquitetura e física
- assets/sounds/ — loops CC0 de Supra (2JZ) + exhaust_ir.wav (Engine Simulator, MIT) + CREDITOS.md

## Rodar

```powershell
cd D:\Motor; & "$env:USERPROFILE\.cargo\bin\cargo.exe" test -p sim-core; & "$env:USERPROFILE\.cargo\bin\cargo.exe" run --release -p rb26-lab
```

Escala de tempo 1,0 para ouvir; W/S acelerador, Q/E marchas, C embreagem, N neutro.
