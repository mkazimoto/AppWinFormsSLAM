# Lidar SLAM Demo

Aplicação Windows Forms em .NET 8 que demonstra o mapeamento 2D de um ambiente e a estimativa da posição de um robô usando varreduras LIDAR sintéticas inspiradas no LDS-01RR.
<img width="1186" height="793" alt="LidarSlamDemo_n08re5j7Kr" src="https://github.com/user-attachments/assets/c3112624-0901-45f3-8cd9-4493f623d91b" />

<img width="1186" height="793" alt="LidarSlamDemo_zlwVLT5zIh" src="https://github.com/user-attachments/assets/86a63c6c-5587-4d32-962f-0dc5c011db6d" />

## Requisitos

- Windows.
- SDK do .NET 8 ou posterior com suporte ao destino .NET 8.

## Executar

Na pasta do projeto, execute:

```powershell
dotnet run --project .\LidarSlamDemo.csproj
```

O comando restaura as dependências necessárias, compila e abre a aplicação.

## Testes e verificação

Verificações de alinhamento inicial, localização, armazenamento, mapa e navegação autônoma:

```powershell
dotnet run -c Release --project .\verification\InitialAlignmentChecks.csproj
```

Sonda de desempenho do núcleo e da renderização do mapa (tempo e alocação por operação; usar sempre em Release para comparar antes/depois):

```powershell
dotnet run -c Release --project .\verification\PerformanceProbe\PerformanceProbe.csproj
```

## Como usar

- **Iniciar**: inicia a movimentação e o mapeamento. Com um mapa salvo carregado (restaurado ao abrir o aplicativo, ao selecionar o ambiente ou após concluir o mapeamento), o botão continua habilitado e inicia a navegação do robô pelo mapa salvo: ele percorre a rota do ambiente usando a localização contra o mapa restaurado, sem alterar o mapa, e retorna ao ponto de origem (onde o mapeamento começou). Ao final, o botão volta a **Iniciar** e a navegação pode ser repetida.
- **Limpeza**: habilitado quando há um mapa salvo carregado no simulador (restaurado ao abrir o aplicativo, ao selecionar o ambiente ou após concluir o mapeamento) e o modo USB está desconectado. Ao clicar, planeja um percurso em faixas paralelas que cobre toda a área livre alcançável do mapa, ignorando os obstáculos temporários, priorizando concluir um cômodo inteiro antes de passar ao próximo cômodo, e retorna ao ponto de origem, e faz o robô percorrê-lo usando a localização contra o mapa salvo, sem alterar o mapa nem o arquivo salvo. Durante a execução, o botão vira **Parar limpeza** e **Iniciar/Pausar** pausa e continua a limpeza. O trecho do percurso já percorrido pelo robô é exibido em vermelho e o restante em azul-claro; o percurso permanece visível no mapa até **Reiniciar** ou trocar de mapa.
- **Pausar / Continuar**: pausa ou retoma o mapeamento, a navegação pelo mapa salvo ou a limpeza pelo percurso planejado.
- **Reiniciar**: apaga o arquivo salvo do ambiente selecionado e reinicia a posição, a rota e o mapa com uma nova varredura inicial.
- **Mapa**: seleciona um dos ambientes de exemplo. Ao trocar de ambiente, a simulação para e o mapa concluído salvo desse ambiente é restaurado, se existir. Um mapeamento incompleto é descartado.
- **Feixes**: seleciona 180 ou 360 feixes por varredura (padrão 180). Na simulação, define o número de raios gerados. No modo USB, o aplicativo agrupa as leituras recebidas no número escolhido de direções, mantendo o retorno mais próximo de cada feixe, sem exigir alteração no firmware do ESP32. Ao trocar a quantidade, o mapeamento atual é reiniciado: na simulação, o mapa salvo do ambiente é restaurado, se existir; no modo USB, a varredura em andamento é descartada e o mapeamento externo recomeça aguardando uma nova varredura. A escolha é salva em `%LOCALAPPDATA%\LidarSlamDemo\beam-settings.json` e restaurada na próxima abertura.
- **USB/COM, Baud e Conectar USB**: seleciona a porta serial do ESP32 e a velocidade de comunicação. Ao conectar, a leitura do simulador é interrompida e cada varredura recebida é adicionada ao mapa. A porta e a velocidade usadas em uma conexão bem-sucedida são salvas em `%LOCALAPPDATA%\LidarSlamDemo\serial-settings.json` e restauradas na próxima abertura; se a porta salva não estiver disponível, a primeira porta encontrada é selecionada. Desconectar retorna ao simulador e reinicia o mapa de demonstração.
- **Navegação autônoma**: com o ESP32 conectado, inicia o mapeamento autônomo. O aplicativo decide e envia um comando por vez, usando as varreduras para explorar as áreas ainda não observadas do mapa e, quando não há mais fronteira alcançável, seguir pelo espaço livre já mapeado de volta ao ponto de origem (0, 0), onde a orientação inicial foi determinada. A navegação pausa enquanto a localização estiver perdida e é interrompida se a localização não voltar, se o robô não responder aos comandos ou se não houver rota livre até a origem.
- **Frente, Girar para Esquerda, Girar para Direita e Voltar**: enviam um comando manual de passo ao ESP32 quando conectado; ficam desabilitados durante a navegação autônoma.

Para receber os dados do LDS-01RR, conecte o ESP32 ao computador por USB e configure o firmware para enviar uma amostra por linha no formato CSV `angulo_graus,distancia_mm`, terminada em `\n`. Exemplo: `0,850` representa um retorno a 850 mm no ângulo 0°. O ângulo deve estar entre 0° e 360°, medido no sentido anti-horário a partir da frente do sensor; a passagem entre os extremos do ângulo fecha uma varredura, e uma inversão do sentido das leituras também fecha, para que amostras perdidas na região entre 270° e 90° não misturem duas voltas. O aplicativo agrupa as leituras de cada volta no número de feixes selecionado (180 ou 360), escolhendo para cada direção o retorno mais próximo; o firmware pode continuar enviando uma amostra por grau. Configure a mesma velocidade serial no firmware e no aplicativo (o padrão é 115200 baud). O firmware do ESP32 deve decodificar o sinal do LDS-01RR; o aplicativo recebe o CSV serial, não o protocolo elétrico/binário nativo do sensor.

Na mesma conexão serial, o aplicativo envia comandos de movimento ao ESP32, um por linha terminada em `\n`: `FRENTE` (avançar um passo), `ESQUERDA` (girar para a esquerda), `DIREITA` (girar para a direita) e `VOLTAR` (recuar um passo). Cada comando representa um passo discreto; o firmware deve executá-lo e continuar enviando as varreduras do LIDAR. Recomenda-se um passo de translação em torno de 10 cm e um passo de giro em torno de 15°, para que a pose continue sendo localizada entre uma varredura e outra. O aplicativo só envia o próximo comando depois que a pose estimada muda, portanto o tamanho real do passo pode ser ajustado no firmware.

O projeto de firmware para ESP32 com o LIDAR LDS-01RR da Xiaomi está disponível em [xiaomi-lidar-lds01rr](https://github.com/mkazimoto/xiaomi-lidar-lds01rr).

No modo USB, o mapeamento aguarda uma varredura que contenha duas paredes perpendiculares próximas. Esse canto define os eixos horizontal e vertical do mapa e a orientação inicial do robô na origem (0, 0). O referencial é girado 90° no sentido horário e depois invertido verticalmente, incluindo os feixes e a orientação do robô. As varreduras anteriores não são adicionadas ao mapa. A orientação é determinada apenas até uma ambiguidade de 90°; não há informação de norte absoluto.

Depois disso o mapa não gira nem se desloca: é a posição e a orientação do robô que se ajustam para encaixar cada varredura no mapa, procurando até 1 m em torno da última pose confiável e em qualquer ângulo. Somente varreduras com encaixe confiável alteram o mapa. Cada célula ocupada acumula evidência: retornos repetidos a confirmam como parede fixa, e feixes de varreduras confiáveis que atravessam a célula sem atingi-la reduzem essa evidência até removê-la. Assim, pessoas, cadeiras e sofás que mudam de posição desaparecem do mapa quando o local fica livre, sem apagar as paredes fixas; paredes fixas não são atravessadas pelos feixes e permanecem no mapa. Como feixes próximos da parede são mais precisos que feixes distantes, uma medição feita mais perto corrige a posição de uma parede definida por feixes distantes, deslocando a célula para a posição mais precisa medida e mantendo a evidência acumulada; medições mais distantes depois disso apenas reforçam a posição corrigida. Um objeto que nunca se move não pode ser distinguido de uma parede e permanece até que os feixes o contradigam. Quando menos de 60% das leituras coincidem com o mapa, ou quando posições diferentes explicam igualmente a varredura (por exemplo, apenas uma parede reta), a barra inferior mostra **Localização perdida: mapa preservado**, a varredura é ignorada, o robô permanece na última pose confiável e os feixes recebidos continuam visíveis nessa pose. As mesmas regras valem para o simulador de demonstração.

O ESP32 envia somente leituras do LIDAR, sem odometria ou pose. Em salas simétricas, giros ou deslocamentos grandes podem ser confundidos com a posição espelhada; se o robô se afastar mais de 1 m enquanto a localização estiver perdida, é preciso trazê-lo de volta. Objetos móveis são removidos do mapa conforme as varreduras seguintes mostram que o local ficou livre; paredes fixas permanecem. Os dados USB não são salvos como mapas concluídos.

Estão disponíveis cinco ambientes: dois cômodos ligados por uma passagem, uma sala aberta, uma sala com uma ilha central, um corredor central com seis salas e um labirinto com divisórias em zigue-zague e colunas. O robô começa no canto superior direito e segue uma rota predefinida para o ambiente escolhido, desviando dos obstáculos, enquanto novas leituras são adicionadas ao mapa. A seleção usa exemplos internos; não há importação de arquivos de mapa.

Ao retornar ao ponto de partida, o robô para e o mapa concluído é salvo automaticamente em JSON na pasta `%LOCALAPPDATA%\LidarSlamDemo\maps`. O arquivo guarda as paredes fixas confirmadas e, separadamente, os obstáculos temporários ainda presentes no momento da conclusão. Cada ambiente tem um arquivo próprio, restaurado ao abrir o aplicativo ou selecionar o ambiente. Concluído o mapeamento (ou restaurado o mapa salvo), **Iniciar** fica habilitado e faz o robô navegar pelo mapa salvo e voltar ao ponto de origem, e **Limpeza** fica habilitado e planeja um percurso que cobre todas as áreas livres do mapa salvo, ignorando os obstáculos temporários, concluindo cada cômodo antes de passar ao próximo, antes de retornar à origem; ambos localizam o robô contra o mapa restaurado e não modificam o mapa nem o arquivo salvo. **Reiniciar** apaga somente o arquivo do ambiente selecionado; os demais permanecem salvos. Se ocorrer erro de leitura, gravação ou exclusão, a aplicação exibe uma mensagem.

Na visualização:

- **Preto**: paredes fixas confirmadas, desenhadas como linhas contínuas suavizadas a partir dos pontos do mapa; paredes ruidosas são ajustadas em segmentos retos para compensar a oscilação das leituras do ESP32, e pontos isolados continuam como pequenos pontos.
- **Laranja**: obstáculos temporários ainda não confirmados como paredes fixas; são removidos quando o local fica livre.
- **Cinza-claro**: áreas percorridas pelos feixes das varreduras já registradas.
- **Branco**: feixes da varredura LIDAR atual.
- **Verde**: posição estimada do robô, com contorno preto.
- **Vermelho**: seta indicando a orientação do robô e trecho do caminho de limpeza já percorrido.
- **Azul-claro**: caminho planejado para a limpeza, cobrindo as áreas livres e retornando à origem; o trecho percorrido passa a ser exibido em vermelho.

A barra inferior mostra a pose estimada (X e Y em metros e orientação em graus), o número de varreduras, o tamanho do mapa em pontos e o erro de correspondência em metros quadrados.

## Funcionamento e limitações

O simulador gera o número configurado de retornos por varredura (90, 180 ou 360, padrão 180), adiciona ruído às leituras — maior para retornos distantes — e à odometria e estima a pose por correspondência da varredura com o mapa construído até então, usando as mesmas regras de mapa do modo USB, incluindo a correção de paredes por feixes mais próximos. O mapa usa células de 2,5 cm e registra os pontos ocupados e as células atravessadas pelos feixes para exibir o histórico. Células recém-observadas são exibidas como obstáculos temporários e passam a paredes fixas após observações repetidas; quando feixes posteriores atravessam uma célula ocupada, ela perde confiança e é removida. A remoção ignora uma margem próxima ao ponto de impacto do feixe, para não corroer paredes por causa de ruído ou de ângulos rasantes. Mapas salvos na grade anterior de 5 cm e no formato anterior continuam disponíveis; os pontos antigos são restaurados como paredes fixas, sem ganho de detalhe nas medições antigas.

A posição e a orientação exibidas são interpoladas entre as estimativas para suavizar a animação, sem alterar a frequência das varreduras.

O aplicativo pode receber varreduras de um ESP32 via USB serial, mas não implementa a decodificação direta do LDS-01RR e, no modo USB, estima a pose apenas pelo LIDAR, sem odometria. A navegação autônoma também depende apenas do mapa e da pose estimados pelo LIDAR: ela se apoia no firmware executar os comandos recebidos e não tem como detectar obstáculos que o LIDAR não vê, como degraus ou objetos baixos. No modo de demonstração, a rota é predefinida e ajustada para desviar dos obstáculos do ambiente, mas não representa navegação autônoma, tanto no mapeamento quanto na navegação pelo mapa salvo; no modo de limpeza, o percurso é planejado sobre o mapa salvo e também não detecta obstáculos ausentes do mapa nem controla um aspirador real. Os resultados e a precisão não são adequados para controle de um robô real.

## Arquivos principais

- [Program.cs](Program.cs): inicialização da aplicação.
- [MainForm.cs](MainForm.cs): interface, controles e atualização da simulação.
- [Esp32LidarSerialReceiver.cs](Esp32LidarSerialReceiver.cs): leitura serial USB, envio de comandos de movimento e delegação do parsing ao `LidarScanParser`.
- [LidarScanParser.cs](LidarScanParser.cs): parsing das linhas CSV recebidas do ESP32, redução para o número configurado de feixes e montagem das varreduras.
- [AutonomousNavigator.cs](AutonomousNavigator.cs): comandos do robô, exploração por fronteiras e retorno ao ponto de origem.
- [CoveragePathPlanner.cs](CoveragePathPlanner.cs): planejamento do percurso de limpeza em faixas paralelas sobre a área livre do mapa salvo, ignorando os obstáculos temporários e concluindo um cômodo inteiro antes de seguir para o próximo.
- [MapCanvas.cs](MapCanvas.cs): desenho do mapa, dos feixes e do robô.
- [WallLineBuilder.cs](WallLineBuilder.cs): conversão dos pontos de parede em polilinhas contínuas e suavizadas para exibição, ajustando nuvens ruidosas em segmentos retos.
- [SlamSimulator.cs](SlamSimulator.cs): ambiente, movimento, leituras sintéticas e estimativa de pose.
- [WallMap.cs](WallMap.cs): detecção centralizada de paredes, obstáculos temporários e espaço livre, compartilhada pela simulação e pelas varreduras recebidas do ESP32.
- [InitialWallAlignment.cs](InitialWallAlignment.cs): detecção do canto de 90° e orientação inicial do mapa.
- [ScanLocalizer.cs](ScanLocalizer.cs): localização do robô no mapa estático.
- [MapStorage.cs](MapStorage.cs): persistência e validação dos mapas concluídos.
- [SerialSettingsStorage.cs](SerialSettingsStorage.cs): persistência da última porta USB/COM e velocidade serial.
- [BeamSettingsStorage.cs](BeamSettingsStorage.cs): persistência do número de feixes escolhido.
- [LidarBeamSettings.cs](LidarBeamSettings.cs): valores suportados e padrão do número de feixes.
- [SlamJsonContext.cs](SlamJsonContext.cs): contexto de serialização JSON com geração de código para mapas, configurações seriais e número de feixes.
- [verification/PerformanceProbe](verification/PerformanceProbe): sonda de desempenho do núcleo e da renderização do mapa.
