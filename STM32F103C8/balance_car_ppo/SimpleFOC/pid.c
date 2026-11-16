#include "PID.h"
#include "foc_utils.h"

void PI_Init(PIController* PIx, float Kp, float Ki, float limit) {
    PIx->Kp = Kp;
    PIx->Ki = Ki;
    PIx->limit = limit;
    PIx->proportional = 0;
    PIx->integral = 0;
}

// PI 控制器函数
float getPI(PIController* PIx, float error){
    float output;
    PIx->proportional = PIx->Kp * error;
    PIx->integral += PIx->Ki * error;
    output = PIx->proportional + PIx->integral;

    if (output > PIx->limit) {
        output = PIx->limit;
        PIx->integral = output - PIx->proportional; 
    } else if (output < -PIx->limit) {
        output = -PIx->limit;
        PIx->integral = output - PIx->proportional;
    }
    return output;
}
