#ifndef Madgwick_6_H_
#define Madgwick_6_H_

extern float Pitch, Roll, Yaw;

void MadgwickAHRSupdate(float gx, float gy, float gz, float ax, float ay, float az);

#endif
