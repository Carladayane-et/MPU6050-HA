#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "hardware/i2c.h"
#include "ssd1306.h"
#include "mqtt.h"
#include "wifi.h"
#include "lwip/ip_addr.h"
#include "lwip/dns.h"
#include "math.h"

#define WIFI_SSID       "SUA_REDE"
#define WIFI_PASS       "SUA_SENHA"

#define MQTT_BROKER_URL "mqtt.iot.natal.br"
#define MQTT_USER       "desafio10"
#define MQTT_PASS       "desafio10.laica"
#define MQTT_CLIENT_ID  "bitdoglab_teste"

#define I2C_SDA  14            // OLED em i2c1 (GPIO14/15)
#define I2C_SCL  15
#define MPU6050_ADDR 0x68
#define GYRO_THRESHOLD 3.0f   // limiar para reduzir ruído
#define CALIB_SAMPLES 500     // amostras para calibração
#define I2C0_SDA 0            // MPU6050 em i2c0 (GPIO0/1)
#define I2C0_SCL 1

const char *TOPICO_MPU6050= "ha/desafio10/carla.alves/MPU6050"; //Tópico MQTT do MPU6050
const uint LED_G = 11; // LED verde

char texto_log[200];

//Configurações para o OLED
uint8_t ssd[ssd1306_buffer_length];
struct render_area frame_area = {
    .start_column = 0,
    .end_column = ssd1306_width - 1,
    .start_page = 0,
    .end_page = ssd1306_n_pages - 1
};

// Protótipos das funções
void mpu6050_init();
void mpu6050_read_raw(int16_t *accel, int16_t *gyro, int16_t *temp);
float mpu6050_temp_celsius(int16_t raw_temp);
float apply_threshold(float value, float threshold);
void calibrate_gyro(float *offsetX, float *offsetY, float *offsetZ);
void publicaPayload(float ax, float ay, float az, float gx, float gy, float gz, float tempC);
void LedVerde();

void setup() {
    stdio_init_all();
    // LED
    gpio_init(LED_G);
    gpio_set_dir(LED_G, GPIO_OUT);
    // I2C OLED em i2c1
    i2c_init(i2c1, ssd1306_i2c_clock * 1000);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
    // I2C MPU6050 em i2c0
    i2c_init(i2c0, 400 * 1000);
    gpio_set_function(I2C0_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C0_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C0_SDA);
    gpio_pull_up(I2C0_SCL);
    // OLED
    ssd1306_init();
    calculate_render_area_buffer_length(&frame_area);
    memset(ssd, 0, ssd1306_buffer_length);
    render_on_display(ssd, &frame_area);
}
// Task do MPU6050 
void vMPU6050Task(void *pvParameters) {
    (void) pvParameters;
    float ax, ay, az, gx, gy, gz, tempC;
    float last_ax = 0, last_ay = 0, last_az = 0;
    float last_gx = 0, last_gy = 0, last_gz = 0;
      
    TickType_t lastPubTick = xTaskGetTickCount(); // tempo da última publicação
    const TickType_t minPeriod = pdMS_TO_TICKS(10000); // período mínimo entre publicações (10s)
    const TickType_t maxPeriod = pdMS_TO_TICKS(60000); // período máximo entre publicações (60s)

    char line[64];
    int16_t accel[3], gyro[3], raw_temp;
    float offsetX = 0, offsetY = 0, offsetZ = 0;
    calibrate_gyro(&offsetX, &offsetY, &offsetZ); // calibra giroscópio

    for (;;) {
        mpu6050_read_raw(accel, gyro, &raw_temp); 

        // Converte leituras
        gx = (gyro[0] / 131.0f) - offsetX;
        gy = (gyro[1] / 131.0f) - offsetY;
        gz = (gyro[2] / 131.0f) - offsetZ;

        // Aplica limiar
        gx = apply_threshold(gx, GYRO_THRESHOLD); 
        gy = apply_threshold(gy, GYRO_THRESHOLD);
        gz = apply_threshold(gz, GYRO_THRESHOLD);

        ax = accel[0] / 16384.0f;
        ay = accel[1] / 16384.0f;
        az = accel[2] / 16384.0f;

        // Converte temperatura
        tempC = mpu6050_temp_celsius(raw_temp);

        // Verifica tempo/publicação
        TickType_t now = xTaskGetTickCount();
        TickType_t elapsed = now - lastPubTick;

        // Verifica se houve mudança significativa
        bool mudou = (fabs(ax - last_ax) > 0.02f) ||
                     (fabs(ay - last_ay) > 0.02f) ||
                     (fabs(az - last_az) > 0.02f) ||
                     (fabs(gx - last_gx) > 0.02f) ||
                     (fabs(gy - last_gy) > 0.02f) ||
                     (fabs(gz - last_gz) > 0.02f) ;

        bool devePublicar = false; // para decidir se publica

        if (mudou && elapsed >= minPeriod) { // mudou e passou o período mínimo
            devePublicar = true; 
        } else if (elapsed >= maxPeriod) {  // passou o período máximo
            devePublicar = true;
        }

        if (devePublicar && mqtt_is_connected()) { // Publica se conectado
            publicaPayload(ax, ay, az, gx, gy, gz, tempC); // Publica no MQTT
            LedVerde(); // Pisca LED verde
            last_ax = ax; last_ay = ay; last_az = az;
            last_gx = gx; last_gy = gy; last_gz = gz;
            lastPubTick = now; // atualiza o tempo da última publicação
        }

        // Atualiza OLED sempre (mesmo sem publicar)
        memset(ssd, 0, ssd1306_buffer_length);

        ssd1306_draw_string(ssd, 0, 0, "----accel:");
        snprintf(line, sizeof(line), "x:-------%.2f", ax);
        ssd1306_draw_string(ssd, 0, 8, line);
        snprintf(line, sizeof(line), "y:-------%.2f", ay);
        ssd1306_draw_string(ssd, 0, 16, line);
        snprintf(line, sizeof(line), "z:-------%.2f", az);
        ssd1306_draw_string(ssd, 0, 24, line);

        ssd1306_draw_string(ssd, 0, 32, "----gyro:");
        snprintf(line, sizeof(line), "x:-------%.2f", gx);
        ssd1306_draw_string(ssd, 0, 40, line);
        snprintf(line, sizeof(line), "y:-------%.2f", gy);
        ssd1306_draw_string(ssd, 0, 48, line);
        snprintf(line, sizeof(line), "z:-------%.2f", gz);
        ssd1306_draw_string(ssd, 0, 56, line);

        render_on_display(ssd, &frame_area); // Atualiza display

        vTaskDelay(pdMS_TO_TICKS(1000)); // Aguarda 1 segundo antes da próxima leitura
    }
}

int main(void) {
    setup();

    // Inicializa MPU6050
    mpu6050_init();
    sleep_ms(200);

    // Wi-Fi
    printf("Iniciando Wi-Fi...\n");
    init_wifi(texto_log);
    printf("%s\n", texto_log);

    connect_to_wifi(WIFI_SSID, WIFI_PASS, texto_log);
    printf("%s\n", texto_log);

    while (!is_connected()) {
        printf("Aguardando conexao Wi-Fi...\n");
        sleep_ms(500);
    }
    printf("Wi-Fi conectado!\n");

    // DNS do broker
    ip_addr_t broker_ip;
    while (dns_gethostbyname(MQTT_BROKER_URL, &broker_ip, NULL, NULL) != ERR_OK) {
        printf("Resolvendo DNS do broker...\n");
        sleep_ms(300);
    }
    printf("Broker IP: %s\n", ipaddr_ntoa(&broker_ip));

    // MQTT
    mqtt_setup(MQTT_CLIENT_ID, ipaddr_ntoa(&broker_ip), MQTT_USER, MQTT_PASS, texto_log);
    printf("%s\n", texto_log);

    while (!mqtt_is_connected()) {
        printf("Aguardando conexao MQTT...\n");
        sleep_ms(500);
    }
    printf("MQTT conectado!\n");
    // Cria task do sensor
    xTaskCreate(vMPU6050Task, "MPU6050 Task", 1024, NULL, 1, NULL);

    // Inicia o scheduler
    vTaskStartScheduler();

    // Nunca deve chegar aqui
    while (true) {}
    return 0;
}

// Funções auxiliares //

// Inicializa o MPU6050
void mpu6050_init() {
    uint8_t buf[2];
    buf[0] = 0x6B; buf[1] = 0x00;  // sai do modo sleep
    i2c_write_blocking(i2c0, MPU6050_ADDR, buf, 2, false);
    buf[0] = 0x1B; buf[1] = 0x00;  // gyro ±250°/s
    i2c_write_blocking(i2c0, MPU6050_ADDR, buf, 2, false);
    buf[0] = 0x1C; buf[1] = 0x00;  // accel ±2g
    i2c_write_blocking(i2c0, MPU6050_ADDR, buf, 2, false);
}
// Lê os valores brutos do acelerômetro, giroscópio e temperatura
void mpu6050_read_raw(int16_t *accel, int16_t *gyro, int16_t *temp) { 
    uint8_t reg = 0x3B;
    uint8_t data[14];
    i2c_write_blocking(i2c0, MPU6050_ADDR, &reg, 1, true);
    i2c_read_blocking(i2c0, MPU6050_ADDR, data, 14, false);

    accel[0] = (data[0] << 8) | data[1];
    accel[1] = (data[2] << 8) | data[3];
    accel[2] = (data[4] << 8) | data[5];
    *temp    = (data[6] << 8) | data[7];
    gyro[0]  = (data[8] << 8) | data[9];
    gyro[1]  = (data[10] << 8) | data[11];
    gyro[2]  = (data[12] << 8) | data[13];
}

// Converte a leitura do registrador para Celsius
float mpu6050_temp_celsius(int16_t raw_temp) {
    return (raw_temp / 340.0f) + 36.53f;
}
// Aplica um limiar para reduzir ruído
float apply_threshold(float value, float threshold) {
    return (value > threshold || value < -threshold) ? value : 0.0f;
}

void calibrate_gyro(float *offsetX, float *offsetY, float *offsetZ) { 
    int32_t sumX = 0, sumY = 0, sumZ = 0; 
    int16_t accel[3], gyro[3], temp;   // adiciona variável temp
    printf("Calibrando giroscópio... mantenha parado\n");
    for (int i = 0; i < CALIB_SAMPLES; i++) {
        mpu6050_read_raw(accel, gyro, &temp);  // passa também o endereço de temp
        sumX += gyro[0];
        sumY += gyro[1];
        sumZ += gyro[2];
        sleep_ms(5);
    }
    *offsetX = (sumX / (float)CALIB_SAMPLES) / 131.0f;
    *offsetY = (sumY / (float)CALIB_SAMPLES) / 131.0f;
    *offsetZ = (sumZ / (float)CALIB_SAMPLES) / 131.0f;
    printf("Offsets: X=%.2f Y=%.2f Z=%.2f dps\n", *offsetX, *offsetY, *offsetZ);
}

// Função para piscar o LED verde
void LedVerde() {
    gpio_put(LED_G, 1);
    vTaskDelay(pdMS_TO_TICKS(200));
    gpio_put(LED_G, 0);
}

// Publica os dados no MQTT 
void publicaPayload(float ax, float ay, float az,
                    float gx, float gy, float gz,
                    float tempC) {
    char payload[512];
    snprintf(payload, sizeof(payload),
        "{"
        "\"team\": \"desafio10\","
        "\"device\": \"bitdoglab_Carla\","
        "\"ssid\": \"%s\","
        "\"sensor\": \"MPU-6050\","
        "\"data\": {"
            "\"accel\": {\"x\": %.2f, \"y\": %.2f, \"z\": %.2f},"
            "\"gyro\": {\"x\": %.2f, \"y\": %.2f, \"z\": %.2f},"
            "\"temperature\": %.2f"
        "}"
        "}",
        WIFI_SSID,
        ax, ay, az,
        gx, gy, gz,
        tempC
    );
    mqtt_comm_publish(TOPICO_MPU6050, (const uint8_t *)payload, strlen(payload));
}