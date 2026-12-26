#include <Arduino.h>
#include "pid.h"

// --------------Configurações----------------
constexpr int PIN_POT = 34;
constexpr int64_t T_SENSOR_US = 10000; //10ms
constexpr int64_t T_CONTROL_US = 20000; //20ms
constexpr float SETPOINT = 0.5f; //Referência normalizada entre 0 e 1
constexpr uint32_t LOAD_US = 0; //Carga Artificial na tarefa de Controle

// ------------Tipos-------------------
struct Sample {int64_t t_us; int value;};
struct CtrlMsg {int64_t t_us; float meas; float u;};

struct Stats{
    volatile uint32_t n = 0;
    volatile uint32_t overruns = 0; // Trabalho terminou depois do próximo release
    volatile int32_t maxAbsLat_us = 0; // Maior atraso ou adiantamento da ativação
};

QueueHandle_t qSensor, qCtrl;
Stats stSensor, stControl;
volatile uint32_t lostSensor = 0, lostCtrl = 0;

// --------------Utilitários de Medição ---------------------
static void markStart(Stats &st, int64_t &release_us){
    int64_t now = esp_timer_get_time();
    if (st.n == 0) release_us = now; // A primeira ativação define a grade
    int32_t lat = (int32_t)(now - release_us);
    if (lat < 0) lat = -lat;
    if (lat > st.maxAbsLat_us) st.maxAbsLat_us = lat;
    st.n = st.n + 1;
}

static void markEnd(Stats &st, int64_t release_us, int64_t period_us){
    if(esp_timer_get_time() > release_us + period_us) st.overruns = st.overruns + 1;
}

static void burn(uint32_t us){ // Ocupa a CPU de propósito
    int64_t end = esp_timer_get_time() + us;
    while(esp_timer_get_time() < end){}
}

// ----------Tarefas---------------
void TaskSensor(void *pv){ // Lê o valor do sensor (potenciômetro)
    int64_t release = 0;
    TickType_t last = xTaskGetTickCount();
    const TickType_t T = pdMS_TO_TICKS(T_SENSOR_US/1000);
    for(;;){
        markStart(stSensor, release );

        Sample s = {esp_timer_get_time(), analogRead(PIN_POT)};
        if(xQueueSend(qSensor, &s, 0) != pdTRUE) lostSensor = lostSensor + 1;

        markEnd(stSensor, release, T_SENSOR_US);
        release += T_SENSOR_US;
        vTaskDelayUntil(&last, T);
    }
}

void TaskControl(void *pv){ // Vê o quanto falta para chegar à referência
    Pid pid;
    pid_init(&pid, 2.0f, 0.5f, 0.0f, 0.02f); // dt = 20ms
    pid_set_limits(&pid, -1.0f, 1.0f);

    int64_t release = 0;
    float meas = 0.0f;
    bool have = false;
    Sample s;
    TickType_t last = xTaskGetTickCount();
    const TickType_t T = pdMS_TO_TICKS(T_CONTROL_US/1000);
    for(;;){
        markStart(stControl, release);

        // Esvazia a fila e fica com a amostra mais recente
        while(xQueueReceive(qSensor, &s, 0) == pdTRUE){
            meas = s.value/4095.0f;
            have = true;
        }

        if(have){
            float u = pid_update(&pid, SETPOINT - meas);
            if (LOAD_US) burn(LOAD_US);
            CtrlMsg m = {esp_timer_get_time(), meas, u};
            if(xQueueSend(qCtrl, &m, 0) != pdTrue) lostCtrl = lostCtrl + 1;
        }

        markEnd(stControl, release, T_CONTROL_US);
        release += T_CONTROL_US;
        vTaskDelayUntil(&last, T);
    }
}

// Exibe no monitor serial da IDE do Arduíno os valores de temperatura e tempo da medida
void TaskLog(void *pv){ 
    CtrlMsg m;
    uint32_t cycles = 0;
    for(;;){
        while (xQueueReceive(qCtrl, &m, 0) == pdTRUE) {
            Serial.printf("C,%lld,%.4f,%.4f\n", m.t_us, m.meas, m.u);
        }
        if (++cycles % 10 == 0) {  // a cada ~1 s
            Serial.printf("# sensor: n=%u jit_max=%dus overruns=%u perdidas=%u | "
            "control: n=%u jit_max=%dus overruns=%u perdidas=%u\n",
            (unsigned)stSensor.n, (int)stSensor.maxAbsLat_us,
            (unsigned)stSensor.overruns, (unsigned)lostSensor,
            (unsigned)stControl.n, (int)stControl.maxAbsLat_us,
            (unsigned)stControl.overruns, (unsigned)lostCtrl);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// Inicialização
void setup(){
    Serial.begin(115200);
    qSensor = xQueueCreate(16, sizeof(Sample));
    qCtrl   = xQueueCreate(16, sizeof(CtrlMsg));
    xTaskCreatePinnedToCore(TaskSensor, "Sensor", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(TaskControl, "Control", 4096, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(TaskLog, "Log", 4096, NULL, 1, NULL, 1);
}

void loop(){
    vTaskDelay(portMAX_DELAY);
}
