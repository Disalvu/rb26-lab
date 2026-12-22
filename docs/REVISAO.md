# Revisão externa — adjudicação do Muse

Este arquivo registra como as revisões trazidas por Vinícius, feitas pelo Gemini, foram tratadas. A regra combinada é: **não aceitar tudo automaticamente; incorporar o que faz sentido físico/numérico e deixar explícito onde há nuance, discordância ou falta de prova**.

## Aceito e incorporado

- Acoplamento rápido entre cilindro, corredores pós-borboleta, coletores dos bancos, bocais das turbinas e wastegates.
- CFL realista para tubos 1D de escape quente.
- Síntese acústica bandlimited a 48 kHz separada da física lenta.
- Threads com triple buffer para renderização e ring buffer SPSC para áudio.
- Diferencial final 3,545:1, bancos de escape 1–2–3/4–5–6 e BOVs de recirculação.
- Embreagem com estados Desacoplada/Escorregando/Travada.
- Inércia variável `J(θ)`, sem dupla contagem de torque de inércia.
- Subpasso limitado por ângulo e por rigidez dos fluidos, com proteção em partida, 0 rpm e rotação negativa.
- Conservação por espécie e energia transportada por entalpia upwind.
- Três pseudoespécies e `c_p(T)` na E4; nada de NOx/CO fingido com zona única + Wiebe.
- Regularização do orifício perto de `P₂/P₁ = 1`.
- Álgebra da embreagem, carga de estrada assinada, sincronizador com capacidade finita e perdas da transmissão.
- Retorno das BOVs depois dos MAFs e antes dos compressores, com referência de vácuo pós-borboletas.
- Borboletas por cabo e marcha lenta por AAC/IAC, sem drive-by-wire inventado.
- Convenções de fase, parâmetros faltantes rotulados e teste de balanceamento do seis em linha.
- Roteiro único E0–E8.
- Núcleo em `f64`, tempo por tick inteiro, benchmark em `--release` e correção de deriva do relógio de áudio.

## Aceito com nuance — discordâncias parciais do Muse

### Volume dos coletores de escape

O Gemini afirmou que cada coletor de banco tem volume na faixa de ~1 litro. A conclusão arquitetural está certa — coletores e bocais pertencem ao caminho rápido — mas o número exato não foi travado como dado de fábrica. Volume de coletor continua parâmetro a levantar com fonte/confiança.

### `libm` determinístico obrigatório

Determinismo entre máquinas é desejável, e funções transcendentais precisam de implementação travada. Mas impor `libm` puro em todo o caminho quente antes de medir pode custar desempenho justamente no orçamento apertado de ~2,5 µs/subpasso a 8.000 rpm. Decisão: preferir `libm` se o benchmark em `--release` aceitar; caso contrário, usar aproximações determinísticas próprias e tabelas pré-calculadas, mantendo replay idêntico dentro da mesma build/plataforma e documentando o limite.

### Polinômios tipo NASA para pseudoespécies

A forma funcional é boa para `c_p(T)`, mas coeficientes de espécies reais não se aplicam automaticamente a pseudoespécies “ar fresco / combustível / produtos”. Eles precisam de ajuste/calibração para a mistura simplificada da E4. Sem isso, trocar `γ` constante por polinômio bonito só muda o tipo de erro.

### Frequência dos tubos 1D

40–100 kHz é a faixa correta para células de 1–2 cm em escape quente com solver explícito. Isso não significa que todo o escape precise nascer 1D nessa resolução. A decisão de escopo continua: começar 0D acoplado, introduzir 1D só onde onda de pressão importar e pagar o custo com benchmark, método das características ou solver implícito se necessário.

## Não aceito como fato sem prova

- Qualquer parâmetro geométrico, massa, volume, perfil de válvula ou boost “de fábrica” sem fonte registrada.
- Qualquer simplificação visual/sonora apresentada como se fosse física resolvida.
- Qualquer número de catálogo — como 280 PS — tratado como verdade absoluta de calibração sem declarar combustível, boost, correção atmosférica e se a curva é no volante ou na roda.

## Checklist incorporado antes de E3/E4/E7

- `mul_add`/FMA, `target-cpu`, flags e versão do compilador entram na política de determinismo bit a bit.
- Pseudoespécies terão composição mássica fixa declarada e polinômios combinados das espécies reais.
- Biela de 121,5 mm ganhou etiqueta de fonte/confiança média, sem confirmação em manual Nissan.
- `ω_carga` roda no subpasso rápido; embreagem Travada não cria fronteira artificial a 4 kHz.
- Perdas da transmissão serão torque dissipativo contínuo, sem salto de eficiência em `τ = 0`.
- Força de inércia sai de `τ_líquido`, mas continua nas cargas estruturais e no atrito dependente de carga.
- Mistura rica queima só o combustível limitado pelo ar; auditoria soma energia térmica + química remanescente.
- AAC/IAC desvia ar já medido, de antes das borboletas para o tubo de equilíbrio pós-borboletas.
- Deriva de áudio corrige por PLL no avanço do tempo físico do sintetizador; entrada `winit` na E0 fica na cadência da janela/controle, sem prometer 1.000 Hz.
- Impulsos acumulados dos turbos incluem turbina, compressor e atrito do eixo antes de atualizar `ω_turbo`.
