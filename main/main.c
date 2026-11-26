// ============================================================================================
// PROJETO: SISTEMA DE CANCELA AUTOMÁTICA E MONITORAMENTO DE VAGAS COM ESP32
// FRAMEWORK: ESP-IDF (Espressif IoT Development Framework)
// LINGUAGEM: C NATIVO COM FreeRTOS
// ============================================================================================

// --------------------------------------------------------------------------------------------
// SEÇÃO 1: INCLUSÃO DE CABEÇALHOS DO SISTEMA E DO ESP-IDF
// --------------------------------------------------------------------------------------------
#include <stdio.h>                     // Biblioteca padrão C para operações de entrada e saída (ex: printf)
#include <string.h>                    // Biblioteca padrão C para manipulação de strings e memória (ex: memset)
#include <stdbool.h>                   // Fornece suporte ao tipo booleano nativo (true/false) em C
#include "esp_idf_version.h"           // Permite verificar a versão do ESP-IDF para compatibilidade de APIs
#include "freertos/FreeRTOS.h"         // Núcleo do sistema operacional de tempo real FreeRTOS
#include "freertos/task.h"             // Funções de gerenciamento de tarefas multithreading do FreeRTOS
#include "freertos/event_groups.h"     // Módulo de grupos de eventos para sincronização entre tarefas
#include "esp_system.h"                // Funções do sistema operacional do ESP32 (ex: reinicialização, chips)
#include "esp_wifi.h"                  // Driver de controle da interface sem fio Wi-Fi do ESP32
#include "esp_event.h"                 // Sistema de loop de eventos assíncronos do ESP-IDF
#include "esp_log.h"                   // Sistema de registro e mensagens de log coloridas via porta serial
#include "nvs_flash.h"                 // Driver de memória não-volátil (NVS), exigida para inicializar o Wi-Fi
#include "esp_netif.h"                 // Camada de interface de rede TCP/IP do ESP-IDF (LwIP)
#include "mqtt_client.h"               // Driver oficial do cliente MQTT (esp-mqtt) da Espressif
#include "driver/gpio.h"               // Driver de controle dos pinos de entrada e saída digital (GPIO)
#include "driver/ledc.h"               // Driver de PWM (LEDC) utilizado para controlar o servomotor SG90
#include "esp_timer.h"                 // Temporizador de alta precisão em microssegundos do ESP32

// --------------------------------------------------------------------------------------------
// SEÇÃO 2: DEFINIÇÕES DE REDE (WI-FI E MQTT)
// --------------------------------------------------------------------------------------------
#define WIFI_SSID             "ProjetoCatracaGrauB"             // Nome da rede Wi-Fi que o ESP32 deve conectar
#define WIFI_PASS             " "           // Senha de segurança para autenticação no Wi-Fi
#define MQTT_BROKER_URI       "mqtt://broker.hivemq.com:1883" // Endereço URI do broker MQTT público HiveMQ
#define TOPICO_VAGA_1         "Alex/estacionamento/vaga1"      // Tópico MQTT para envio do status da Vaga 1
#define TOPICO_VAGA_2         "Alex/estacionamento/vaga2"      // Tópico MQTT para envio do status da Vaga 2
#define MSG_VAGA_LIVRE        "vaga livre"                // Mensagem MQTT para status de vaga livre / desocupada
#define MSG_VAGA_OCUPADA      "vaga ocupada"              // Mensagem MQTT para status de vaga ocupada

// --------------------------------------------------------------------------------------------
// SEÇÃO 3: MAPEAMENTO DE HARDWARE (PINAGEM DO ESP32)
// --------------------------------------------------------------------------------------------
// Sensores Infravermelhos da Cancela (Detectam obstáculos com nível lógico LOW)
#define PINO_SENSOR_ENTRADA   GPIO_NUM_32                 // GPIO 32: Sensor antes da cancela (chegada do carro)
#define PINO_SENSOR_SAIDA     GPIO_NUM_33                 // GPIO 33: Sensor após a cancela (passagem do carro)

// Sensores Infravermelhos das Vagas (Detectam presença de veículo com nível lógico LOW)
#define PINO_SENSOR_VAGA1     GPIO_NUM_18                 // GPIO 18: Sensor óptico da Vaga 1
#define PINO_SENSOR_VAGA2     GPIO_NUM_19                 // GPIO 19: Sensor óptico da Vaga 2

// Atuador da Cancela (Servomotor SG90 com sinal PWM)
#define PINO_SERVO_CANCELA    GPIO_NUM_4                  // GPIO 4: Pino gerador do sinal PWM para o servo

// Sinalizadores Visuais (LEDs indicadores para as vagas de estacionamento)
#define PINO_LED_VERDE_V1     GPIO_NUM_13                 // GPIO 13: LED Verde Vaga 1 (indica vaga livre)
#define PINO_LED_VERM_V1      GPIO_NUM_14                 // GPIO 14: LED Vermelho Vaga 1 (indica vaga ocupada)
#define PINO_LED_VERDE_V2     GPIO_NUM_27                 // GPIO 27: LED Verde Vaga 2 (indica vaga livre)
#define PINO_LED_VERM_V2      GPIO_NUM_26                 // GPIO 26: LED Vermelho Vaga 2 (indica vaga ocupada)

// --------------------------------------------------------------------------------------------
// SEÇÃO 4: CONFIGURAÇÕES MECÂNICAS DO SERVOMOTOR E PARÂMETROS DE SENSORES
// --------------------------------------------------------------------------------------------
#define SERVO_TIMER_RES           LEDC_TIMER_16_BIT           // Resolução de 16 bits para o temporizador PWM (0 a 65535)
#define SERVO_FREQ_HZ             50                          // Frequência de 50 Hz padrão para servomotores analógicos
#define SERVO_PERIODO_US          20000                       // Período total de um ciclo PWM em microssegundos (20 ms)
#define SERVO_PULSO_0_GRAUS       800                         // Largura de pulso em microssegundos para 0° fechado (típico: 700 a 1000 us)
#define SERVO_PULSO_90_GRAUS      1600                        // Largura de pulso em microssegundos para aberto (típico: 1400 a 2000 us)
#define TEMPO_SEGURANCA_MS        1000                        // Intervalo de segurança da cancela (1000 ms)
#define TEMPO_DEBOUNCE_MS         100                         // Tempo mínimo de sinal estável para sensores da cancela (filtro anti-ruído)
#define TEMPO_DEBOUNCE_VAGA_MS    100                         // Tempo mínimo de sinal estável para registrar pulso da vaga (filtro anti-ruído)
#define SENSOR_VAGA_NIVEL_ATIVO   0                           // Nível lógico do pulso (0 = LOW para IR HW-488/TCRT5000/botão com Pull-Up; 1 = HIGH)

// --------------------------------------------------------------------------------------------
// SEÇÃO 5: MÁQUINA DE ESTADOS FINITA (FSM) DA CANCELA
// --------------------------------------------------------------------------------------------
typedef enum {
    CANCELA_ESTADO_FECHADA,               // Cancela abaixada (0°), aguardando veículo no sensor de entrada
    CANCELA_ESTADO_ABERTA_AGUARDANDO,     // Cancela levantada (90°), aguardando veículo atingir o sensor de saída
    CANCELA_ESTADO_VEICULO_PASSANDO,      // Veículo está passando e obstruindo o sensor de saída
    CANCELA_ESTADO_AGUARDANDO_SEGURANCA   // Sensor liberado; aguardando 1 segundo para abaixar a cancela
} estado_cancela_t;

// --------------------------------------------------------------------------------------------
// SEÇÃO 6: TAGS DE LOG E VARIÁVEIS GLOBAIS DE CONTROLE
// --------------------------------------------------------------------------------------------
static const char *TAG_SISTEMA = "ESTACIONAMENTO";       // Tag identificadora geral para os logs no terminal serial
static const char *TAG_WIFI    = "WIFI";                 // Tag identificadora dos eventos de rede Wi-Fi
static const char *TAG_MQTT    = "MQTT";                 // Tag identificadora dos eventos do protocolo MQTT
static const char *TAG_CANCELA = "CANCELA";              // Tag identificadora das ações da cancela

static esp_mqtt_client_handle_t cliente_mqtt = NULL;     // Ponteiro de controle para a instância do cliente MQTT
static bool mqtt_conectado = false;                      // Flag booleana que sinaliza se o MQTT está autenticado e conectado

// Estados das vagas no modo pulso/toggle (false = livre, true = ocupada)
static bool vaga1_ocupada = false;                       // Estado lógico da Vaga 1 (inicia como livre)
static bool vaga2_ocupada = false;                       // Estado lógico da Vaga 2 (inicia como livre)
static bool sincronizar_mqtt_vagas = false;              // Solicita envio de status quando o MQTT conectar/reconectar

// --------------------------------------------------------------------------------------------
// SEÇÃO 7: PROTÓTIPOS DAS FUNÇÕES
// --------------------------------------------------------------------------------------------
static void inicializar_nvs(void);                       // Inicializa a partição de memória flash NVS
static void inicializar_gpios(void);                     // Configura a direção e pull-ups de todas as GPIOs
static void inicializar_servo_pwm(void);                 // Configura o módulo de PWM LEDC para controlar o servo
static void definir_posicao_cancela(int angulo);         // Define a posição angular (0° ou 90°) do servomotor
static void inicializar_wifi(void);                      // Configura e inicia o subsistema Wi-Fi Station
static void manipulador_eventos_wifi(void *arg, esp_event_base_t base, int32_t id, void *dados); // Trata eventos Wi-Fi
static void inicializar_mqtt(void);                      // Configura e inicia o cliente MQTT
static void manipulador_eventos_mqtt(void *arg, esp_event_base_t base, int32_t id, void *dados); // Trata eventos MQTT
static void tarefa_cancela(void *parametros);            // Tarefa FreeRTOS dedicada ao ciclo da cancela
static void tarefa_vagas(void *parametros);              // Tarefa FreeRTOS dedicada ao monitoramento das vagas

// --------------------------------------------------------------------------------------------
// SEÇÃO 8: PONTO DE ENTRADA DO FIRMWARE (app_main)
// --------------------------------------------------------------------------------------------
void app_main(void) {
    ESP_LOGI(TAG_SISTEMA, "=================================================="); // Linha divisória de log
    ESP_LOGI(TAG_SISTEMA, "   SISTEMA DE CANCELA E VAGAS ESP32 (ESP-IDF)     "); // Título do projeto
    ESP_LOGI(TAG_SISTEMA, "=================================================="); // Linha divisória de log

    inicializar_nvs();                                   // Inicializa a memória flash necessária para o driver Wi-Fi
    inicializar_gpios();                                 // Configura os modos de operação das GPIOs (sensores e LEDs)
    inicializar_servo_pwm();                             // Inicializa o gerador de pulsos PWM para o servomotor
    definir_posicao_cancela(0);                          // Move o servo para 0 graus (cancela fechada no boot)

    inicializar_wifi();                                  // Inicia a pilha TCP/IP e conecta à rede sem fio
    inicializar_mqtt();                                  // Configura e conecta ao broker público MQTT

    // Criação das tarefas multithread preemptivas gerenciadas pelo FreeRTOS
    // Tarefa 1: Cuida exclusivamente do controle e da máquina de estados da cancela automática
    xTaskCreate(
        tarefa_cancela,                                  // Função que contém o loop da tarefa
        "tarefa_cancela",                                // Nome textual da tarefa para identificação no sistema
        4096,                                            // Tamanho da pilha (stack) alocada em bytes para a tarefa
        NULL,                                            // Parâmetro opcional passado para a tarefa
        5,                                               // Prioridade de execução (prioridade alta para resposta rápida)
        NULL                                             // Handle da tarefa (não necessário neste momento)
    );

    // Tarefa 2: Cuida do monitoramento contínuo das vagas, acionamento de LEDs e envio de telemetria MQTT
    xTaskCreate(
        tarefa_vagas,                                    // Função que contém o loop da tarefa
        "tarefa_vagas",                                  // Nome textual da tarefa para depuração
        4096,                                            // Tamanho da pilha alocada em bytes
        NULL,                                            // Parâmetro opcional
        4,                                               // Prioridade de execução no FreeRTOS
        NULL                                             // Handle da tarefa
    );

    ESP_LOGI(TAG_SISTEMA, "Tarefas FreeRTOS criadas e escalonadas com sucesso."); // Confirmação de boot concluído
}

// --------------------------------------------------------------------------------------------
// SEÇÃO 9: INICIALIZAÇÃO DE HARDWARE E PERIFÉRICOS
// --------------------------------------------------------------------------------------------

/**
 * Inicializa a partição de memória não-volátil (Non-Volatile Storage).
 * Obrigatório no ESP-IDF antes de utilizar o rádio Wi-Fi ou Bluetooth.
 */
static void inicializar_nvs(void) {
    esp_err_t retorno = nvs_flash_init();               // Tenta inicializar a memória NVS padrão
    if (retorno == ESP_ERR_NVS_NO_FREE_PAGES || retorno == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());              // Apaga a memória NVS se estiver corrompida ou sem espaço
        retorno = nvs_flash_init();                      // Reinicializa a partição NVS limpa
    }
    ESP_ERROR_CHECK(retorno);                            // Valida se o retorno da inicialização foi bem-sucedido
    ESP_LOGI(TAG_SISTEMA, "Memoria NVS inicializada."); // Registra o sucesso da operação
}

/**
 * Configura as direções das GPIOs (entradas para sensores e saídas para LEDs).
 */
static void inicializar_gpios(void) {
    // Configuração dos pinos de entrada dos sensores ópticos infravermelhos
    gpio_config_t config_sensores = {
        .pin_bit_mask = (1ULL << PINO_SENSOR_ENTRADA) |  // Adiciona o pino do sensor de entrada da cancela
                        (1ULL << PINO_SENSOR_SAIDA)   |  // Adiciona o pino do sensor de saída da cancela
                        (1ULL << PINO_SENSOR_VAGA1)   |  // Adiciona o pino do sensor de presença da Vaga 1
                        (1ULL << PINO_SENSOR_VAGA2),     // Adiciona o pino do sensor de presença da Vaga 2
        .mode = GPIO_MODE_INPUT,                         // Define as GPIOs selecionadas no modo entrada digital
        .pull_up_en = GPIO_PULLUP_ENABLE,                // Habilita o resistor interno de elevação (PULL-UP)
        .pull_down_en = GPIO_PULLDOWN_DISABLE,           // Desabilita o resistor interno de redução (PULL-DOWN)
        .intr_type = GPIO_INTR_DISABLE                   // Desabilita interrupções por enquanto (leitura por amostragem)
    };
    gpio_config(&config_sensores);                       // Aplica as configurações aos pinos dos sensores

    // Configuração dos pinos de saída dos LEDs de status das vagas
    gpio_config_t config_leds = {
        .pin_bit_mask = (1ULL << PINO_LED_VERDE_V1) |    // Adiciona o pino do LED Verde da Vaga 1
                        (1ULL << PINO_LED_VERM_V1)  |    // Adiciona o pino do LED Vermelho da Vaga 1
                        (1ULL << PINO_LED_VERDE_V2) |    // Adiciona o pino do LED Verde da Vaga 2
                        (1ULL << PINO_LED_VERM_V2),      // Adiciona o pino do LED Vermelho da Vaga 2
        .mode = GPIO_MODE_OUTPUT,                        // Configura os pinos selecionados como saída digital
        .pull_up_en = GPIO_PULLUP_DISABLE,               // Desabilita resistores de pull-up nos LEDs
        .pull_down_en = GPIO_PULLDOWN_DISABLE,           // Desabilita resistores de pull-down nos LEDs
        .intr_type = GPIO_INTR_DISABLE                   // Sem interrupções para pinos de saída
    };
    gpio_config(&config_leds);                           // Aplica as configurações aos pinos dos LEDs

    // Garante que todos os LEDs iniciem desligados (nível lógico 0)
    gpio_set_level(PINO_LED_VERDE_V1, 0);                // Desliga LED Verde da Vaga 1
    gpio_set_level(PINO_LED_VERM_V1,  0);                // Desliga LED Vermelho da Vaga 1
    gpio_set_level(PINO_LED_VERDE_V2, 0);                // Desliga LED Verde da Vaga 2
    gpio_set_level(PINO_LED_VERM_V2,  0);                // Desliga LED Vermelho da Vaga 2

    ESP_LOGI(TAG_SISTEMA, "Pinos GPIO de sensores e LEDs configurados com sucesso.");
}

/**
 * Inicializa o periférico de PWM por hardware (LEDC) para acionamento do servomotor SG90.
 */
static void inicializar_servo_pwm(void) {
    // Configuração do temporizador do controlador LEDC
    ledc_timer_config_t config_timer_ledc = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,         // Modo de baixa velocidade padrão do ESP32
        .timer_num        = LEDC_TIMER_0,                // Utiliza o temporizador de hardware número 0
        .duty_resolution  = SERVO_TIMER_RES,             // Resolução configurada para 16 bits (0 a 65535)
        .freq_hz          = SERVO_FREQ_HZ,               // Frequência de 50 Hz (período de repetição de 20 ms)
        .clk_cfg          = LEDC_AUTO_CLK                // Seleciona a fonte de relógio automática ideal
    };
    ledc_timer_config(&config_timer_ledc);               // Aplica a configuração ao temporizador LEDC

    // Configuração do canal de saída PWM associado ao pino da cancela
    ledc_channel_config_t config_canal_ledc = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,           // Deve coincidir com o speed_mode do timer configurado
        .channel        = LEDC_CHANNEL_0,                // Aloca o canal PWM número 0
        .timer_sel      = LEDC_TIMER_0,                  // Associa este canal ao temporizador 0 configurado acima
        .intr_type      = LEDC_INTR_DISABLE,             // Não necessita de interrupções de hardware
        .gpio_num       = PINO_SERVO_CANCELA,            // Define a GPIO 4 como a saída física do sinal PWM
        .duty           = 0,                             // Inicia o ciclo de trabalho (duty cycle) em zero
        .hpoint         = 0                              // Ponto de início do pulso PWM
    };
    ledc_channel_config(&config_canal_ledc);             // Aplica a configuração ao canal PWM do servomotor

    ESP_LOGI(TAG_CANCELA, "PWM LEDC do servomotor configurado a 50Hz no pino GPIO %d.", PINO_SERVO_CANCELA);
}

/**
 * Converte um ângulo em graus (0° a 90°) na largura de pulso correspondente e atualiza o PWM.
 */
static void definir_posicao_cancela(int angulo) {
    uint32_t pulso_us;                                   // Variável para armazenar a largura de pulso em microssegundos

    if (angulo <= 0) {                                   // Se o ângulo solicitado for menor ou igual a 0 graus
        pulso_us = SERVO_PULSO_0_GRAUS;                  // Aplica a largura de pulso de repouso (500 us)
    } else {                                             // Se for o comando de abertura da cancela
        pulso_us = SERVO_PULSO_90_GRAUS;                 // Aplica a largura de pulso de abertura (1500 us)
    }

    // Calcula o valor do ciclo de trabalho (duty cycle) baseado na resolução de 16 bits:
    // Duty = (Pulso em microssegundos * (2^16 - 1)) / Período Total (20000 microssegundos)
    uint32_t valor_duty = (uint32_t)(((uint64_t)pulso_us * 65535ULL) / SERVO_PERIODO_US);

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, valor_duty); // Grava o novo valor de duty cycle no canal
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);          // Atualiza os registradores de hardware imediatamente
}

// --------------------------------------------------------------------------------------------
// SEÇÃO 10: GERENCIAMENTO DE CONEXÃO WI-FI (PILHA ESP-NETIF)
// --------------------------------------------------------------------------------------------

/**
 * Trata eventos de rede do ESP32 (desconexão, reconexão e obtenção de IP).
 */
static void manipulador_eventos_wifi(void *arg, esp_event_base_t base, int32_t id, void *dados) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) { // Evento: interface Wi-Fi pronta para conectar
        ESP_LOGI(TAG_WIFI, "Interface iniciada. Conectando-se ao ponto de acesso...");
        esp_wifi_connect();                                 // Inicia o processo de conexão física ao roteador
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) { // Evento: queda de sinal ou desconexão
        ESP_LOGW(TAG_WIFI, "Desconectado do Wi-Fi. Tentando reconexao automatica...");
        esp_wifi_connect();                                 // Solicita nova tentativa de reconexão
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) { // Evento: endereço IP atribuído via DHCP
        ip_event_got_ip_t *evento = (ip_event_got_ip_t *)dados; // Converte a estrutura de dados do evento
        ESP_LOGI(TAG_WIFI, "Conectado com sucesso! Endereco IP obtido: " IPSTR, IP2STR(&evento->ip_info.ip));
    }
}

/**
 * Configura o modo Wi-Fi Station do ESP32 com autenticação WPA/WPA2.
 */
static void inicializar_wifi(void) {
    ESP_ERROR_CHECK(esp_netif_init());                   // Inicializa a camada TCP/IP subjacente
    ESP_ERROR_CHECK(esp_event_loop_create_default());    // Cria o loop de eventos padrão do sistema
    esp_netif_create_default_wifi_sta();                 // Cria a interface de rede padrão no modo Station

    wifi_init_config_t config_inicial = WIFI_INIT_CONFIG_DEFAULT(); // Carrega os parâmetros padrões de inicialização
    ESP_ERROR_CHECK(esp_wifi_init(&config_inicial));     // Inicializa o subsistema de rádio Wi-Fi com os parâmetros

    // Registra o tratador de eventos para qualquer evento da base WIFI_EVENT
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &manipulador_eventos_wifi, NULL, NULL));

    // Registra o tratador de eventos especificamente para a obtenção de endereço IP (IP_EVENT_STA_GOT_IP)
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &manipulador_eventos_wifi, NULL, NULL));

    // Estrutura com as credenciais da rede sem fio fornecida pelo usuário
    wifi_config_t config_wifi = {
        .sta = {
            .ssid = WIFI_SSID,                           // Define o SSID da rede Wi-Fi configurada
            .password = WIFI_PASS,                       // Define a senha de acesso da rede (vazio "" se for aberta)
            .threshold.authmode = WIFI_AUTH_OPEN,        // Permite conectar tanto a redes abertas (sem senha) quanto com senha (WPA/WPA2)
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));   // Configura o ESP32 explicitamente no modo Station
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &config_wifi)); // Define as credenciais na interface
    ESP_ERROR_CHECK(esp_wifi_start());                    // Ativa a interface de rádio Wi-Fi
}

// --------------------------------------------------------------------------------------------
// SEÇÃO 11: GERENCIAMENTO DE CONEXÃO MQTT (CLIENTE ESP-MQTT)
// --------------------------------------------------------------------------------------------

/**
 * Trata os eventos assíncronos do protocolo MQTT (conectado, desconectado, erro).
 */
static void manipulador_eventos_mqtt(void *arg, esp_event_base_t base, int32_t id, void *dados) {
    switch ((esp_mqtt_event_id_t)id) {
        case MQTT_EVENT_CONNECTED:                        // Evento: conexão aceita com sucesso pelo broker MQTT
            ESP_LOGI(TAG_MQTT, "Conectado com sucesso ao Broker MQTT (%s)!", MQTT_BROKER_URI);
            mqtt_conectado = true;                        // Atualiza a flag de conexão para permitir publicações
            sincronizar_mqtt_vagas = true;                // Solicita sincronização imediata dos estados das vagas via MQTT
            break;

        case MQTT_EVENT_DISCONNECTED:                     // Evento: queda de conexão com o broker MQTT
            ESP_LOGW(TAG_MQTT, "Conexao com o broker MQTT perdida. Aguardando reconexao automatica...");
            mqtt_conectado = false;                       // Desativa a flag para pausar envios
            break;

        case MQTT_EVENT_ERROR:                            // Evento: erro de transporte TCP ou autenticação
            ESP_LOGE(TAG_MQTT, "Ocorreu um erro no cliente MQTT.");
            break;

        default:                                          // Outros eventos (publicação entregue, subscrições, etc.)
            break;
    }
}

/**
 * Configura e inicia o cliente MQTT utilizando a biblioteca oficial esp-mqtt.
 * Possui diretivas de compilação para garantir total compatibilidade com ESP-IDF v4.x e v5.x.
 */
static void inicializar_mqtt(void) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    // Sintaxe de configuração para versões modernas do ESP-IDF (versão 5.0 ou superior)
    esp_mqtt_client_config_t config_mqtt = {
        .broker.address.uri = MQTT_BROKER_URI,           // Endereço URI com protocolo e porta do broker
    };
#else
    // Sintaxe de configuração para versões legadas do ESP-IDF (versão 4.x)
    esp_mqtt_client_config_t config_mqtt = {
        .uri = MQTT_BROKER_URI,                          // Endereço URI do broker
    };
#endif

    cliente_mqtt = esp_mqtt_client_init(&config_mqtt);   // Cria a instância e aloca recursos para o cliente MQTT
    // Registra o manipulador de eventos no cliente MQTT criado
    esp_mqtt_client_register_event(cliente_mqtt, ESP_EVENT_ANY_ID, manipulador_eventos_mqtt, NULL);
    esp_mqtt_client_start(cliente_mqtt);                 // Inicia a tarefa de segundo plano do cliente MQTT
}

// --------------------------------------------------------------------------------------------
// SEÇÃO 12: FUNÇÃO AUXILIAR DE FILTRO ANTI-RUÍDO (DEBOUNCE DIGITAL)
// --------------------------------------------------------------------------------------------

/**
 * Filtro de debounce digital: só confirma a mudança de estado de um sensor
 * se a nova leitura física permanecer contínua por pelo menos o tempo configurado em milissegundos.
 * Elimina 100% de ruídos elétricos, oscilações de contato mecânico e variações causadas pelo servomotor.
 */
static int ler_sensor_com_debounce(gpio_num_t pino, int *estado_estavel, int64_t *tempo_inicio_mudanca, int tempo_debounce_ms) {
    int leitura_bruta = gpio_get_level(pino); // Lê o nível lógico bruto no pino

    if (leitura_bruta != *estado_estavel) {
        // Se a leitura for diferente do estado atualmente aceito
        if (*tempo_inicio_mudanca == 0) {
            *tempo_inicio_mudanca = esp_timer_get_time(); // Inicia a contagem de persistência
        } else if ((esp_timer_get_time() - *tempo_inicio_mudanca) >= (tempo_debounce_ms * 1000LL)) {
            *estado_estavel = leitura_bruta; // Sinal persistiu estável pelo tempo configurado: aceita a mudança!
            *tempo_inicio_mudanca = 0;       // Reseta o cronômetro
        }
    } else {
        // Se a leitura voltou ao estado anterior (ruído passageiro)
        *tempo_inicio_mudanca = 0;           // Descarta o ruído imediatamente
    }

    return *estado_estavel;                  // Retorna o estado validado e estável
}

// --------------------------------------------------------------------------------------------
// SEÇÃO 13: TAREFA DO CICLO DA CANCELA COM ANTI-RUÍDO (FreeRTOS)
// --------------------------------------------------------------------------------------------

/**
 * Tarefa preemptiva do FreeRTOS responsável pela Máquina de Estados da Cancela.
 * Utiliza o filtro de debounce para evitar pulsos conflitantes de abertura/fechamento.
 */
static void tarefa_cancela(void *parametros) {
    estado_cancela_t estado_atual = CANCELA_ESTADO_FECHADA; // Inicia a máquina no estado de cancela abaixada (0°)
    int64_t tempo_liberacao_us = 0;                         // Marca temporal de quando o feixe foi liberado
    int64_t tempo_abertura_us = 0;                          // Marca temporal do momento em que a cancela abriu

    // Estados validados e cronômetros de debounce individuais para cada sensor
    int estavel_entrada = 1;                                // Inicia considerando entrada livre (1 = HIGH)
    int64_t tempo_mudanca_entrada = 0;

    int estavel_saida = 1;                                  // Inicia considerando saída livre (1 = HIGH)
    int64_t tempo_mudanca_saida = 0;

    while (1) {                                             // Loop contínuo da tarefa FreeRTOS
        // Realiza a leitura filtrada (só aceita mudança se o sensor segurar por >= TEMPO_DEBOUNCE_MS)
        int sensor_entrada = ler_sensor_com_debounce(PINO_SENSOR_ENTRADA, &estavel_entrada, &tempo_mudanca_entrada, TEMPO_DEBOUNCE_MS);
        int sensor_saida   = ler_sensor_com_debounce(PINO_SENSOR_SAIDA,   &estavel_saida,   &tempo_mudanca_saida,   TEMPO_DEBOUNCE_MS);

        switch (estado_atual) {
            // ESTADO 1: Cancela fechada aguardando detecção estável no sensor de aproximação
            case CANCELA_ESTADO_FECHADA:
                if (sensor_entrada == 0) {                  // Se o sensor de entrada detectar veículo de forma estável
                    ESP_LOGI(TAG_CANCELA, "Veiculo detectado na entrada! Levantando cancela...");
                    definir_posicao_cancela(90);            // Aciona o PWM para levantar a cancela
                    tempo_abertura_us = esp_timer_get_time(); // Marca o instante em que abriu
                    estado_atual = CANCELA_ESTADO_ABERTA_AGUARDANDO; // Avança para aguardar o carro na saída
                }
                break;

            // ESTADO 2: Cancela mantida aberta aguardando o veículo atingir o sensor de saída
            case CANCELA_ESTADO_ABERTA_AGUARDANDO:
                // Trava de segurança temporal: aguarda no mínimo 600ms após a abertura da cancela
                // para ignorar transientes de corrente do servo ou falsos disparos imediatos na saída
                if ((esp_timer_get_time() - tempo_abertura_us) < 600000LL) {
                    break;
                }

                if (sensor_saida == 0) {                    // Se o sensor de saída acusar obstáculo real (carro passando)
                    ESP_LOGI(TAG_CANCELA, "Veiculo alcancou o sensor de saida. Travessia em curso...");
                    estado_atual = CANCELA_ESTADO_VEICULO_PASSANDO; // Transiciona para monitorar passagem
                }
                break;

            // ESTADO 3: O veículo está fisicamente bloqueando o feixe do sensor de saída
            case CANCELA_ESTADO_VEICULO_PASSANDO:
                if (sensor_saida == 1) {                    // Sensor de saída liberado de forma estável (carro passou)
                    ESP_LOGI(TAG_CANCELA, "Veiculo liberou o sensor de saida. Aguardando intervalo de seguranca de 1s...");
                    tempo_liberacao_us = esp_timer_get_time(); // Marca a estampa temporal atual em microssegundos
                    estado_atual = CANCELA_ESTADO_AGUARDANDO_SEGURANCA; // Inicia a contagem de segurança
                }
                break;

            // ESTADO 4: Aguardando o intervalo de segurança de 1 segundo antes de baixar a cancela
            case CANCELA_ESTADO_AGUARDANDO_SEGURANCA:
                // Medida de proteção: caso o sensor de saída seja reobstruído durante o segundo de segurança
                if (sensor_saida == 0) {                    // Sensor de saída bloqueado novamente
                    ESP_LOGW(TAG_CANCELA, "Obstaculo detectado novamente na saida! Pausando fechamento...");
                    estado_atual = CANCELA_ESTADO_VEICULO_PASSANDO; // Retorna ao estado de passagem do veículo
                    break;
                }

                // Verifica se decorreu 1 segundo completo
                if ((esp_timer_get_time() - tempo_liberacao_us) >= (TEMPO_SEGURANCA_MS * 1000LL)) {
                    ESP_LOGI(TAG_CANCELA, "Tempo de seguranca finalizado. Abaixando cancela para 0 graus...");
                    definir_posicao_cancela(0);             // Aciona o PWM para retornar o servo a 0°
                    estado_atual = CANCELA_ESTADO_FECHADA;  // Retorna ao estado inicial de prontidão
                    ESP_LOGI(TAG_CANCELA, "Cancela fechada. Ciclo finalizado com exito.");
                }
                break;
        }

        // Suspende a tarefa por 20 milissegundos para ceder tempo de processamento ao sistema FreeRTOS
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// --------------------------------------------------------------------------------------------
// SEÇÃO 14: TAREFA DO MONITORAMENTO DAS VAGAS POR PULSO (TOGGLE) COM DEBOUNCE
// --------------------------------------------------------------------------------------------

/**
 * Tarefa preemptiva responsável pelo monitoramento das vagas por chaveamento de pulso (Toggle).
 * A cada pulso válido (transição estável para o nível ativo SENSOR_VAGA_NIVEL_ATIVO):
 * 1. Alterna o estado da vaga (Livre <-> Ocupada).
 * 2. Atualiza imediatamente os LEDs (Verde = Livre, Vermelho = Ocupada).
 * 3. Envia publicação MQTT assíncrona ("vaga livre" / "vaga ocupada").
 * Possui controle de borda para impedir duplo acionamento contínuo enquanto o feixe/botão estiver pressionado.
 */
static void tarefa_vagas(void *parametros) {
    // Inicialização dos LEDs para o estado inicial padrão (Livre: Verde LIGADO, Vermelho DESLIGADO)
    gpio_set_level(PINO_LED_VERDE_V1, vaga1_ocupada ? 0 : 1);
    gpio_set_level(PINO_LED_VERM_V1,  vaga1_ocupada ? 1 : 0);
    gpio_set_level(PINO_LED_VERDE_V2, vaga2_ocupada ? 0 : 1);
    gpio_set_level(PINO_LED_VERM_V2,  vaga2_ocupada ? 1 : 0);

    // Estados estáveis para debounce e controle de borda
    int estavel_v1 = gpio_get_level(PINO_SENSOR_VAGA1);
    int ultimo_nivel_v1 = estavel_v1;
    int64_t tempo_mudanca_v1 = 0;

    int estavel_v2 = gpio_get_level(PINO_SENSOR_VAGA2);
    int ultimo_nivel_v2 = estavel_v2;
    int64_t tempo_mudanca_v2 = 0;

    ESP_LOGI(TAG_SISTEMA, "Monitoramento de vagas iniciado: Modo PULSO/TOGGLE com debounce de %d ms.", TEMPO_DEBOUNCE_VAGA_MS);

    while (1) {
        // Sincronização inicial ou pós-reconexão com o broker MQTT
        if (sincronizar_mqtt_vagas && mqtt_conectado && cliente_mqtt != NULL) {
            sincronizar_mqtt_vagas = false;
            esp_mqtt_client_publish(cliente_mqtt, TOPICO_VAGA_1, vaga1_ocupada ? MSG_VAGA_OCUPADA : MSG_VAGA_LIVRE, 0, 1, 0);
            esp_mqtt_client_publish(cliente_mqtt, TOPICO_VAGA_2, vaga2_ocupada ? MSG_VAGA_OCUPADA : MSG_VAGA_LIVRE, 0, 1, 0);
            ESP_LOGI(TAG_MQTT, "Status das vagas sincronizado com o broker: Vaga 1 = '%s', Vaga 2 = '%s'",
                     vaga1_ocupada ? MSG_VAGA_OCUPADA : MSG_VAGA_LIVRE,
                     vaga2_ocupada ? MSG_VAGA_OCUPADA : MSG_VAGA_LIVRE);
        }

        // Leitura com filtro anti-ruído (debounce) dos sensores de pulso das vagas
        int nivel_atual_v1 = ler_sensor_com_debounce(PINO_SENSOR_VAGA1, &estavel_v1, &tempo_mudanca_v1, TEMPO_DEBOUNCE_VAGA_MS);
        int nivel_atual_v2 = ler_sensor_com_debounce(PINO_SENSOR_VAGA2, &estavel_v2, &tempo_mudanca_v2, TEMPO_DEBOUNCE_VAGA_MS);

        // ====================================================================================
        // CONTROLE POR PULSO (TOGGLE) - VAGA 1
        // ====================================================================================
        // Borda ativa: detecta quando o sinal transita para o nível ativo configurado
        if (nivel_atual_v1 == SENSOR_VAGA_NIVEL_ATIVO && ultimo_nivel_v1 != SENSOR_VAGA_NIVEL_ATIVO) {
            vaga1_ocupada = !vaga1_ocupada; // Alterna o estado da vaga (Livre <-> Ocupada)

            // Atualiza os LEDs indicadores da Vaga 1
            if (vaga1_ocupada) {
                gpio_set_level(PINO_LED_VERDE_V1, 0); // Apaga LED Verde
                gpio_set_level(PINO_LED_VERM_V1,  1); // Acende LED Vermelho
                ESP_LOGI(TAG_SISTEMA, "[VAGA 1] Pulso detectado! Status alternado para: OCUPADA");
            } else {
                gpio_set_level(PINO_LED_VERDE_V1, 1); // Acende LED Verde
                gpio_set_level(PINO_LED_VERM_V1,  0); // Apaga LED Vermelho
                ESP_LOGI(TAG_SISTEMA, "[VAGA 1] Pulso detectado! Status alternado para: LIVRE");
            }

            // Publica o novo estado no tópico MQTT correspondente
            if (mqtt_conectado && cliente_mqtt != NULL) {
                esp_mqtt_client_publish(cliente_mqtt, TOPICO_VAGA_1, vaga1_ocupada ? MSG_VAGA_OCUPADA : MSG_VAGA_LIVRE, 0, 1, 0);
                ESP_LOGI(TAG_MQTT, "Publicado em '%s': %s", TOPICO_VAGA_1, vaga1_ocupada ? MSG_VAGA_OCUPADA : MSG_VAGA_LIVRE);
            }
        }
        ultimo_nivel_v1 = nivel_atual_v1; // Atualiza o histórico para detecção de borda no próximo ciclo

        // ====================================================================================
        // CONTROLE POR PULSO (TOGGLE) - VAGA 2
        // ====================================================================================
        // Borda ativa: detecta quando o sinal transita para o nível ativo configurado
        if (nivel_atual_v2 == SENSOR_VAGA_NIVEL_ATIVO && ultimo_nivel_v2 != SENSOR_VAGA_NIVEL_ATIVO) {
            vaga2_ocupada = !vaga2_ocupada; // Alterna o estado da vaga (Livre <-> Ocupada)

            // Atualiza os LEDs indicadores da Vaga 2
            if (vaga2_ocupada) {
                gpio_set_level(PINO_LED_VERDE_V2, 0); // Apaga LED Verde
                gpio_set_level(PINO_LED_VERM_V2,  1); // Acende LED Vermelho
                ESP_LOGI(TAG_SISTEMA, "[VAGA 2] Pulso detectado! Status alternado para: OCUPADA");
            } else {
                gpio_set_level(PINO_LED_VERDE_V2, 1); // Acende LED Verde
                gpio_set_level(PINO_LED_VERM_V2,  0); // Apaga LED Vermelho
                ESP_LOGI(TAG_SISTEMA, "[VAGA 2] Pulso detectado! Status alternado para: LIVRE");
            }

            // Publica o novo estado no tópico MQTT correspondente
            if (mqtt_conectado && cliente_mqtt != NULL) {
                esp_mqtt_client_publish(cliente_mqtt, TOPICO_VAGA_2, vaga2_ocupada ? MSG_VAGA_OCUPADA : MSG_VAGA_LIVRE, 0, 1, 0);
                ESP_LOGI(TAG_MQTT, "Publicado em '%s': %s", TOPICO_VAGA_2, vaga2_ocupada ? MSG_VAGA_OCUPADA : MSG_VAGA_LIVRE);
            }
        }
        ultimo_nivel_v2 = nivel_atual_v2; // Atualiza o histórico para detecção de borda no próximo ciclo

        // Pausa de 20 ms para amostragem responsiva sem sobrecarregar a CPU
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
