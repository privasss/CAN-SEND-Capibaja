#include <mcp_can.h>
#include <SPI.h>
#include <Wire.h>               
#include <Adafruit_MLX90614.h> 
#include <math.h>

const int SPI_CS_PIN = 5;
const int PINO_NTC = 35;
const int PINO_RPM_TX = 32;

MCP_CAN CAN0(SPI_CS_PIN);
Adafruit_MLX90614 mlx = Adafruit_MLX90614();

volatile int pulsos_contador = 0;
volatile unsigned long ultimo_tempo_valido = 0; 
const unsigned long DEBOUNCE_DELAY = 3000; 
unsigned long tempoAnterior = 0;
int rpm_tx = 0;

const float R_FIXO = 10000.0;
const float VREF = 3.3;

void IRAM_ATTR aoMudarEstadoTX() {
    int estadoAtual = digitalRead(PINO_RPM_TX);
    if (estadoAtual == LOW) { 
        unsigned long tempo_agora = micros();
        if (tempo_agora - ultimo_tempo_valido > DEBOUNCE_DELAY) {
            pulsos_contador++;
            ultimo_tempo_valido = tempo_agora;
        }
    }
}

void setup() {
    Serial.begin(115200);
    
    pinMode(PINO_RPM_TX, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PINO_RPM_TX), aoMudarEstadoTX, CHANGE);

    if (!mlx.begin()) {
        // Ignora aviso se nao conectado no teste
    }

    CAN0.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ);
    CAN0.setMode(MCP_NORMAL);
}

void loop() {
    unsigned long tempoAtual = millis();
    if (tempoAtual - tempoAnterior >= 1000) {
        noInterrupts();
        int pulsos = pulsos_contador;
        pulsos_contador = 0;
        interrupts();
        rpm_tx = pulsos * 60; 
        tempoAnterior = tempoAtual;
    }

    int adc = analogRead(PINO_NTC);
    float tensao = adc * (VREF / 4095.0);
    float r_ntc = (tensao * R_FIXO) / (VREF - tensao);
    float temp_k = 1.0 / (0.001330 + 0.000253 * log(r_ntc));
    int temp_ntc = (int)(temp_k - 273.15 + 0.5);

    int temp_cvt = (int)mlx.readObjectTempC();

    byte data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = (byte)temp_ntc;        
    data[1] = (byte)temp_cvt;        
    data[2] = (rpm_tx >> 8) & 0xFF;  
    data[3] = rpm_tx & 0xFF;          

    CAN0.sendMsgBuf(0x036, 0, 8, data);

    Serial.println(String(rpm_tx) + "," + String(temp_ntc) + "," + String(temp_cvt));
    delay(200); 
}