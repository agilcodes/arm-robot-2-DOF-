#include <Arduino.h>
#include <math.h>

float xEE = 40.0;
float yEE = 25.0;


void inverseKinematics();
void setJointServo(int servoId, int val);

void setup() {  
  Serial.begin(115200);
  delay(3000);
  inverseKinematics();
}

void loop() {
}

void inverseKinematics() {
  // TODO
  const float L1 = 31.0; 
  const float L2 = 31.0;
  const float MAX_ANGLE = 200.0; 
  const float MAX_ANALOG = 4095.0; 

 
  float r_sq = (xEE * xEE) + (yEE * yEE);
  float r = sqrt(r_sq);

  
  if (r > (L1 + L2) || r == 0.0) {
    Serial.printf("Can not reach. X=%.2f Y=%.2f\n", xEE, yEE);
    return;
  }

  
  float sin_theta2 = (r_sq - (L1 * L1) - (L2 * L2)) / (2.0 * L1 * L2);

  
  if (sin_theta2 > 1.0) sin_theta2 = 1.0;
  if (sin_theta2 < -1.0) sin_theta2 = -1.0;

  
  float cos_beta = ((L1 * L1) + r_sq - (L2 * L2)) / (2.0 * L1 * r);
  if (cos_beta > 1.0) cos_beta = 1.0;
  if (cos_beta < -1.0) cos_beta = -1.0;

  float alpha = atan2(yEE, xEE); // Sudut vektor target terhadap sumbu-X
  float beta = acos(cos_beta);

  
  float theta2_rad = asin(sin_theta2);
  float theta1_rad = alpha + beta;

  float theta1_deg = theta1_rad * (180.0 / PI);
  float theta2_deg = theta2_rad * (180.0 / PI);

  
  if (theta1_deg < 0) {
    theta1_deg += 360.0;
  }

  
  bool valid = (theta1_deg >= 0.0 && theta1_deg <= MAX_ANGLE) &&
               (theta2_deg >= 0.0 && theta2_deg <= MAX_ANGLE);

  
  if (!valid) {
    float theta2_alt_rad = PI - theta2_rad;
    
    float theta1_alt_rad = alpha - beta; 

    float theta1_alt_deg = theta1_alt_rad * (180.0 / PI);
    float theta2_alt_deg = theta2_alt_rad * (180.0 / PI);

    if (theta1_alt_deg < 0) theta1_alt_deg += 360.0;
    if (theta2_alt_deg > 180.0) theta2_alt_deg -= 360.0;

    if ((theta1_alt_deg >= 0.0 && theta1_alt_deg <= MAX_ANGLE) &&
        (theta2_alt_deg >= 0.0 && theta2_alt_deg <= MAX_ANGLE)) {
      theta1_deg = theta1_alt_deg;
      theta2_deg = theta2_alt_deg;
      valid = true;
    }
  }

  
  if (!valid) {
    Serial.printf("Can not reach. X=%.2f Y=%.2f\n", xEE, yEE);
  } else {
    // Konversi sudut (0 - 200 derajat) ke nilai analog (0 - 4095)
    int val1 = round((theta1_deg / MAX_ANGLE) * MAX_ANALOG);
    int val2 = round((theta2_deg / MAX_ANGLE) * MAX_ANALOG);

    
    setJointServo(1, val1);
    setJointServo(2, val2);
  }

  if (!valid) {
    Serial.printf("Can not reach. X=%.2f Y=%.2f\n", xEE, yEE);
  } else {
    // Konversi sudut (0 - 200 derajat) ke nilai analog (0 - 4095)
    int val1 = round((theta1_deg / MAX_ANGLE) * MAX_ANALOG);
    int val2 = round((theta2_deg / MAX_ANGLE) * MAX_ANALOG);

 
    setJointServo(1, val1);
    setJointServo(2, val2);

    
    Serial.printf("Sudut Servo 1 (theta1): %.2f derajat\n", theta1_deg);
    Serial.printf("Sudut Servo 2 (theta2): %.2f derajat\n", theta2_deg);
  }
  
}

void setJointServo(int servoId, int val) {
  Serial.printf("Servo %d set to %d analog value\n", servoId, val);
}