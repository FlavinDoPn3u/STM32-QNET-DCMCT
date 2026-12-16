# STM32-QNET-DCMCT

Repositório complementar ao Trabalho de Conclusão de Curso intitulado **Projeto e implementação de um sistema embarcado para acionamento e controle de sistemas dinâmicos didáticos**, desenvolvido no curso de Engenharia de Controle e Automação da Universidade Federal de Itajubá (UNIFEI), campus de Itabira.

## Objetivo

Desenvolvimento de uma interface eletrônica e embarcada baseada no microcontrolador STM32G474RE para substituição parcial das funções de aquisição e atuação da plataforma NI ELVIS II+, preservando a utilização do módulo Quanser QNET DC Motor Control Trainer (DCMCT) e do ambiente LabVIEW.

## Estrutura do repositório

| Diretório | Conteúdo |
|---|---|
| Firmware | Projeto do firmware desenvolvido no STM32CubeIDE. |
| LabVIEW | Instrumentos virtuais desenvolvidos para comunicação com o microcontrolador. |
| Dados experimentais | Planilhas de caracterização, calibração e validação experimental. |
| Resultados | Gráficos e registros dos ensaios realizados. |

## Plataforma de desenvolvimento

- Placa NUCLEO-G474RE;
- Microcontrolador STM32G474RE;
- STM32CubeIDE 1.16.0;
- NI LabVIEW 2020 SP1;
- NI-VISA;
- Quanser QNET DCMCT.

## Características da interface

- Geração de sinais analógicos de comando por DAC de 12 bits;
- Aquisição dos sinais de corrente e velocidade por ADC com DMA e oversampling;
- Aquisição dos sinais do encoder por temporizador de 32 bits;
- Comunicação serial a 115200 baud (8N1);
- Calibração digital dos canais analógicos;
- Supervisão da comunicação e das condições de operação pelo firmware.

## Instituição

Universidade Federal de Itajubá — UNIFEI

Instituto de Ciências Tecnológicas — ICT

Engenharia de Controle e Automação

Itabira — MG, 2026.
