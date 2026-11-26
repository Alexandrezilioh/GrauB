# Sistema de Cancela Automática e Monitoramento de Vagas (ESP32 - ESP-IDF)

Este projeto implementa o firmware de nível industrial para o kit de desenvolvimento **ESP32**, utilizando o **ESP-IDF (Espressif IoT Development Framework)** com **FreeRTOS** e linguagem **C**.

---

## 1. Estrutura do Projeto no VS Code

O projeto está estruturado de forma compatível tanto com o **PlatformIO** quanto com a **Extensão Oficial ESP-IDF** no VS Code:

```text
GrauB/
├── .gitignore             # Arquivos gerados e temporários ignorados pelo Git
├── CMakeLists.txt         # Arquivo de configuração CMake raiz do ESP-IDF
├── platformio.ini         # Configuração do PlatformIO (framework = espidf, src_dir = main)
├── README.md              # Documentação técnica e guia do projeto
├── .vscode/
│   └── extensions.json    # Recomendações de extensões para o VS Code
└── main/
    ├── CMakeLists.txt     # Registro do componente 'main' do ESP-IDF
    └── main.c             # Código-fonte em C nativo com FreeRTOS e comentários linha a linha
```

---

## 2. Mapeamento de Hardware (Pinagem do ESP32)

| Dispositivo / Componente | Função | GPIO ESP32 | Modo Elétrico / Sinal |
| :--- | :--- | :--- | :--- |
| **Sensor Entrada Cancela** | Detecta carro antes da cancela | **GPIO 32 (D32)** | `GPIO_MODE_INPUT` com `PULLUP` (`0` = Carro presente) |
| **Sensor Saída Cancela** | Detecta carro após a cancela | **GPIO 33 (D33)** | `GPIO_MODE_INPUT` com `PULLUP` (`0` = Carro presente) |
| **Servomotor SG90** | Movimento da haste (0° fechada, 90° aberta) | **GPIO 4 (D4)** | PWM via driver LEDC (50 Hz, 16 bits) |
| **Sensor Vaga 1** | Presença de veículo na Vaga 1 | **GPIO 18 (D18)** | `GPIO_MODE_INPUT` com `PULLUP` (`0` = Ocupada) |
| **LED Verde Vaga 1** | Sinaliza Vaga 1 Livre | **GPIO 13 (D13)** | `GPIO_MODE_OUTPUT` (`1` = Aceso) |
| **LED Vermelho Vaga 1** | Sinaliza Vaga 1 Ocupada | **GPIO 14 (D14)** | `GPIO_MODE_OUTPUT` (`1` = Aceso) |
| **Sensor Vaga 2** | Presença de veículo na Vaga 2 | **GPIO 19 (D19)** | `GPIO_MODE_INPUT` com `PULLUP` (`0` = Ocupada) |
| **LED Verde Vaga 2** | Sinaliza Vaga 2 Livre | **GPIO 27 (D27)** | `GPIO_MODE_OUTPUT` (`1` = Aceso) |
| **LED Vermelho Vaga 2** | Sinaliza Vaga 2 Ocupada | **GPIO 26 (D26)** | `GPIO_MODE_OUTPUT` (`1` = Aceso) |

---

## 3. Arquitetura Multitarefa FreeRTOS

O firmware divide suas responsabilidades em duas tarefas concorrentes e preemptivas:

```
                  ┌─────────────────────────────────────────┐
                  │          app_main (Inicialização)       │
                  │  NVS ➔ GPIOs ➔ LEDC PWM ➔ Wi-Fi ➔ MQTT │
                  └──────────────────┬──────────────────────┘
                                     │
                     ┌───────────────┴───────────────┐
                     ▼                               ▼
       ┌───────────────────────────┐   ┌───────────────────────────┐
       │   tarefa_cancela (Pri: 5) │   │    tarefa_vagas (Pri: 4)  │
       ├───────────────────────────┤   ├───────────────────────────┤
       │ • Máquina de Estados FSM  │   │ • Leitura Sensores Vagas  │
       │ • Leitura GPIO 32 e 33    │   │ • Controle LEDs Locais    │
       │ • Controle PWM do Servo   │   │ • Publicação MQTT Otimizada│
       │ • Timer não bloqueante 1s │   │ • Loop a cada 50 ms       │
       │ • Loop a cada 20 ms       │   │                           │
       └───────────────────────────┘   └───────────────────────────┘
```

---

## 4. Máquina de Estados da Cancela (FSM)

```mermaid
stateDiagram-v2
    [*] --> CANCELA_ESTADO_FECHADA : Servo em 0 graus

    CANCELA_ESTADO_FECHADA --> CANCELA_ESTADO_ABERTA_AGUARDANDO : Sensor Entrada == LOW -> Abre Servo (90 graus)

    CANCELA_ESTADO_ABERTA_AGUARDANDO --> CANCELA_ESTADO_VEICULO_PASSANDO : Sensor Saida == LOW (Carro alcancou a saida)

    CANCELA_ESTADO_VEICULO_PASSANDO --> CANCELA_ESTADO_AGUARDANDO_SEGURANCA : Sensor Saida == HIGH (Feixe liberado) -> Marca tempo via esp_timer

    CANCELA_ESTADO_AGUARDANDO_SEGURANCA --> CANCELA_ESTADO_VEICULO_PASSANDO : Sensor Saida == LOW (Reobstrucao preventiva)
    CANCELA_ESTADO_AGUARDANDO_SEGURANCA --> CANCELA_ESTADO_FECHADA : Decorreu 1 segundo -> Fecha Servo (0 graus)
```

---

## 5. IoT e Comunicação MQTT

* **Broker:** `mqtt://broker.hivemq.com:1883`
* **Driver:** `esp-mqtt` oficial da Espressif
* **Tópicos:**
  * `estacionamento/vaga1` ➔ Cargas úteis: `"livre"` ou `"ocupada"`
  * `estacionamento/vaga2` ➔ Cargas úteis: `"livre"` ou `"ocupada"`
* **Otimização:** As publicações só são transmitidas quando o estado físico da vaga é alterado, eliminando tráfego desnecessário na rede.

---

## 6. Como Compilar e Gravar no VS Code

### Opção A: Usando a Extensão PlatformIO no VS Code
1. Abra a pasta `GrauB` no VS Code.
2. No arquivo `main/main.c`, altere as constantes de Wi-Fi:
   ```c
   #define WIFI_SSID   "SUA_REDE_WIFI"
   #define WIFI_PASS   "SUA_SENHA_WIFI"
   ```
3. Na barra inferior do VS Code:
   * Clique em **Build (✓)** para compilar com o ESP-IDF.
   * Clique em **Upload (➔)** para gravar no ESP32.
   * Clique no ícone de tomada (**Monitor Serial**) para ver os logs do `esp_log` a **115200 baud**.

### Opção B: Usando a Extensão Oficial ESP-IDF
1. Abra o projeto no VS Code com a extensão **ESP-IDF** instalada e configurada.
2. Pressione `Ctrl+E` depois `B` para compilar (`idf.py build`).
3. Pressione `Ctrl+E` depois `F` para gravar (`idf.py flash`).
4. Pressione `Ctrl+E` depois `M` para abrir o monitor serial (`idf.py monitor`).
