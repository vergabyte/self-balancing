#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050.h"

MPU6050 mpu;

int16_t ax, ay, az;
int16_t gx, gy, gz;

int resax, resay, resaz;

// rotation around x-axis: roll (ax)
// ratation around y-axis: pitch  (ay)
// rotation around z-axis: yaw   (az)

void setup() 
{
    Wire.begin();
    Serial.begin(9600);
    mpu.initialize();
    //Serial.println("roll(x) \t pitch(y) \t yaw(z)");
}
void loop()  
{
    mpu.getMotion6(&ay, &ax, &az, &gx, &gy, &gz);
    resay = map(ay, -17000, 17000, -100, 180);
    resax = map(ax, -17000, 17000, -100, 180);
    resaz = map(az, -17000, 17000, -100, 180);

    Serial.print(resax);
    Serial.print(' ');
    Serial.print(resay);
    Serial.print(' ');
    Serial.println(resaz);

    /*Serial.print(resax);
    Serial.print(" \t\t ");
    Serial.print(resay);
    Serial.print(" \t\t ");
    Serial.println(resaz);*/
    
    delay(100);
}
