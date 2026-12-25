# Lidar SLAM Demo

<img width="1186" height="793" alt="LidarSlamDemo_DpOgoLrkFQ" src="https://github.com/user-attachments/assets/f9d6993d-bab0-4123-9b72-e17e98c9b6a5" />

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
- **Reiniciar**: apaga o arquivo salvo do ambiente selecionado e reinicia a posição, a rota e o mapa com uma nova varredura inicial.
- **Mapa**: seleciona um dos ambientes de exemplo. Ao trocar de ambiente, a simulação para e o mapa concluído salvo desse ambiente é restaurado, se existir. Um mapeamento incompleto é descartado.

Estão disponíveis três ambientes: dois cômodos ligados por uma passagem, uma sala aberta e uma sala com uma ilha central. O robô começa no canto superior direito e segue uma rota predefinida para o ambiente escolhido enquanto novas leituras são adicionadas ao mapa. A seleção usa exemplos internos; não há importação de arquivos de mapa.

Ao retornar ao ponto de partida, o robô para e o mapa concluído é salvo automaticamente em JSON na pasta `%LOCALAPPDATA%\LidarSlamDemo\maps`. Cada ambiente tem um arquivo próprio, restaurado ao abrir o aplicativo ou selecionar o ambiente. **Reiniciar** apaga somente o arquivo do ambiente selecionado; os demais permanecem salvos. Se ocorrer erro de leitura, gravação ou exclusão, a aplicação exibe uma mensagem.

Na visualização:

- **Preto**: paredes e obstáculos mapeados.
- **Cinza-claro**: áreas percorridas pelos feixes das varreduras já registradas.
- **Branco**: feixes da varredura LIDAR atual.
- **Verde**: posição estimada do robô, com contorno preto.
- **Vermelho**: seta indicando a orientação do robô.

A barra inferior mostra a pose estimada (X e Y em metros e orientação em graus), o número de varreduras, o tamanho do mapa em pontos e o erro de correspondência em metros quadrados.

## Funcionamento e limitações

O simulador gera até 180 retornos por varredura, adiciona ruído às leituras e à odometria e estima a pose por correspondência da varredura com o mapa construído até então. O mapa registra os pontos ocupados e as células atravessadas pelos feixes, atualizando ambos conforme o robô se move.

A posição e a orientação exibidas são interpoladas entre as estimativas para suavizar a animação, sem alterar a frequência das varreduras.

Esta é uma demonstração visual: não há comunicação com um LIDAR físico, leitura de porta serial ou implementação do protocolo LDS-01RR. A rota é predefinida e não representa navegação autônoma; os resultados e a precisão não são adequados para controle de um robô real.

## Arquivos principais

- [Program.cs](Program.cs): inicialização da aplicação.
- [MainForm.cs](MainForm.cs): interface, controles e atualização da simulação.
- [MapCanvas.cs](MapCanvas.cs): desenho do mapa, dos feixes e do robô.
- [SlamSimulator.cs](SlamSimulator.cs): ambiente, movimento, leituras sintéticas e estimativa de pose.
- [MapStorage.cs](MapStorage.cs): persistência e validação dos mapas concluídos.
