# Lidar SLAM Demo

<img width="1186" height="793" alt="LidarSlamDemo_UoZqfnlM4s" src="https://github.com/user-attachments/assets/1bb5cd65-b693-48c8-9864-918ab137d28c" />

Aplicação Windows Forms em .NET 8 que demonstra o mapeamento 2D de um ambiente e a estimativa da posição de um robô usando varreduras LIDAR sintéticas inspiradas no LDS-01RR.

## Requisitos

- Windows.
- SDK do .NET 8 ou posterior com suporte ao destino .NET 8.

## Executar

Na pasta do projeto, execute:

```powershell
dotnet run --project .\LidarSlamDemo.csproj
```

O comando restaura as dependências necessárias, compila e abre a aplicação.

## Como usar

- **Iniciar**: inicia a movimentação e o mapeamento.
- **Pausar / Continuar**: pausa ou retoma a simulação.
- **Reiniciar**: interrompe a simulação e reinicia a posição, a rota e o mapa com uma nova varredura inicial.

O ambiente simulado contém dois cômodos ligados por uma passagem. O robô segue uma rota predefinida pelos dois cômodos enquanto novas leituras são adicionadas ao mapa.

Na visualização:

- **Preto**: paredes e obstáculos mapeados.
- **Branco**: feixes da varredura LIDAR atual.
- **Verde**: posição estimada do robô; a linha indica sua orientação.

A barra inferior mostra a pose estimada (X e Y em metros e orientação em graus), o número de varreduras, o tamanho do mapa em pontos e o erro de correspondência em metros quadrados.

## Funcionamento e limitações

O simulador gera até 180 retornos por varredura, adiciona ruído às leituras e à odometria e estima a pose por correspondência da varredura com o mapa construído até então. O mapa é uma grade de pontos ocupados, atualizada conforme o robô se move.

Esta é uma demonstração visual: não há comunicação com um LIDAR físico, leitura de porta serial ou implementação do protocolo LDS-01RR. A rota é predefinida e não representa navegação autônoma; os resultados e a precisão não são adequados para controle de um robô real.

## Arquivos principais

- [Program.cs](Program.cs): inicialização da aplicação.
- [MainForm.cs](MainForm.cs): interface, controles e atualização da simulação.
- [MapCanvas.cs](MapCanvas.cs): desenho do mapa, dos feixes e do robô.
- [SlamSimulator.cs](SlamSimulator.cs): ambiente, movimento, leituras sintéticas e estimativa de pose.
