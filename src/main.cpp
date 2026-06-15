
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
// #include <Kalman.h> 
#include <math.h>

#include <micro_ros_platformio.h>
#include <rmw_microros/rmw_microros.h>

//RCL is the Raw client libary, a love level ros2 C api
//rclc is a wrapper for RCL for easier coding
#include <geometry_msgs/msg/vector3.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/imu.h>

//from IMU libary we're saying our modules's variable will be called mpu
Adafruit_MPU6050 mpu;

//topic channel handel one specific topic name + message type  combo that will be outputted
rcl_publisher_t imu_publisher;
//publisher for kalman filter
rcl_publisher_t Kalam_filter; 

//We dont need a node for our new publisher one will do 
  //rcl_node_t knode 

//Ros2 node our id
rcl_node_t node;
//ros2 session context is what establishses the connection for our micro ros agent
rclc_support_t support;
//Memory Allocator where we will store all of our data
rcl_allocator_t allocator;

// float ds = millis();
//Msg the for the Raw sensor and the one that has gone through the kalman filter
sensor_msgs__msg__Imu imu_msg;
// sensor_msgs__msg__Imu filtered_imu_msg;
geometry_msgs__msg__Vector3 filtered_msg;

// rcl_publisher_t pub_filtered;    


// rcl_publisher_t pub_raw_accel;   
// rcl_publisher_t pub_gyro_only;   

// unsigned long lasttime = micros();
unsigned long lasttime = 0;
//
// unsigned long lastTime = 0;
// void KalamFilter(float accelAngelx, float accelAngely, float accelAngelz){

/*Kalamstate struct will hold everything the filter needs to remember between our loop calls */
struct KalamState{
  //The angle that has been filted in degress 
  float angle;

  //The bais for our gyro drift which can start at 0 
  float bias;

  //Covariance matrix p will track how uncertain we are with angle and bias
  //P grows with every predit step 
  //and P shrinks with every update step
  float P[2][2];
  //Qangle Lower -> Smooth and slower, higher is responsive but noisier
  //Qbias -> Lower statble bias, whiel higher makes it redo the bias faster
  //Qmeasure -> the lower R is the more we trust our accel data the higher less we trust
  float Q_angle;
  float Qbias;
  float Rmeasure;

  //just initalizing the struct vars
  KalamState(){
    angle = 0.0f;
    bias = 0.0f;
    P[0][0] = 0.0f;
    P[1][0] = 0.0f;
    P[0][1] = 0.0f;
    P[1][1] = 0.0f;

    //Qangle is the confidence in the gyro model which feeds into p growth lower is trust the hyro more between measurements, with howmuch angle uncertaitnly grows per second: 0.0001f - 1.0f 
    //0.0001 is extreme smoothing and is very slow to react to fast movement with the higher we go the less filtering of the angle we get 
    //if our output feels laggy when we tilt rotate etc we should raise it here
    Q_angle =   0.001f;
    //bias is the confience that biases stays constant feeds  p[1][1] grotwhs with the lower assume bias is stable
    //with the change being how fast the filter is allowed to re leran the gyro dfrit 0.0001 the biases is solied and we re learn over a period of mins 
    //and 0.1 it relears bias quickly and any + after that could introduce osicllation
    //we should only raise if we notice the angle drift after the sensor has been running for a while
    Qbias = 0.03f;
    //rmeasure is the confisnce in the accelerormeter which feeds as the denom of k the hier is ti is means k stays small and the accel has less influence 
    //0.001 we trust the accel almost complete  with the higher we go the less we trust our accelerotuemter 
    //5 is about where we start to get sluggish and 50 is where we really dont trust our accel 
    //
    Rmeasure = 1.0f;

  }
};

//one per axis
//pitch is up and down rotation on x going by gyro pitch rate
KalamState kalamPitch;

//roll is the left right rotation around y by gyro roll rate
KalamState kalamRoll;
// double KALAM(double U){
//   static const double R = 40;
//   static const double H = 1.00;
//   static double Q = 10;

// }

float pitchOffset = 0.0f;
float rollOffset  = 0.0f;

//We run all 5 steps for one axis and return the filtred angle
/*k - is the mem of the filter such as the bias, p that we will need for the next loop
accelangle is our measurement with the atan2 being derived from gravity projection 
gyro rate is our model input converted to degres which feeds the prediction step as w
dy is the real elapses seconds from micros() */
float KalamFilter(KalamState &k, float accelAngle, float gyroRate, float dt){
//static double P = 0;
//tatic double U_hat = 0;
//static double K = 0;

  //predict state
  // x = x + (w - bias) * dt
  float w = gyroRate - k.bias;
  k.angle += w *dt;
  //pred covariance
  //  P = F·P·F + Q  //We're adding thismuch of uncertaintly per seocn based on the gyro
  k.P[0][0] += dt * (dt * k.P[1][1] - k.P[0][1] - k.P[1][0] + k.Q_angle);
  //
  k.P[0][1] -= dt * k.P[1][1];
  k.P[1][0] -= dt * k.P[1][1];  
  k.P[1][1] += k.Qbias * dt;

//   K = P * H / (H * P);
//   U_hat = U_hat + K *(U - H * U_hat);

//   P 

  //k gain S = p[0][0] + r
  //k = p * h /s
  //how much is our total uncertaintly
  float S  = k.P[0][0] + k.Rmeasure;  
  //how much should we correct our angle
  //if k0 is near 1 then we trust the accel heavily if its near 0 then we trust the gyro more and dont use the accel as much
  float K0 = k.P[0][0]/S;            
  //How much should we correct our bias
  float K1 = k.P[1][0]/S;
  //innovation = z - x
  // so angle += ko * inn
  //and bias += k1 * inn;
  //our measurement - prediction

  //state update y = z - x
  //x = x + K * y 
  float inn = accelAngle - k.angle;  
  //how much we should nudge our angle towards the measurement
  k.angle += K0 * inn;
  //to check how much our gyro is drifting for our offset
  k.bias += K1 * inn;  
  
  //covariance update P = (I - K * H) * P -> I is the new matrix
  //H = [1,0]
  float P00_old = k.P[0][0]; 
  float P01_old = k.P[0][1];  
  //Angle Variance We're adding
  k.P[0][0] -= K0 *P00_old;
  //angle bias
  k.P[0][1] -= K0 * P01_old;
  //bias angle 
  k.P[1][0] -= K1* P00_old; 
  //Bias variance
  k.P[1][1] -= K1 *P01_old;


  return k.angle;  
}



// }
void setup() {
  //coms baud (this uses UART to communicate)
  // Serial.begin(9600);
  Serial.begin(115200);
  delay(500);

  // micro-ROS serial transport
  // This is the communcation channel is configuring the pipe for UART comm
  set_microros_serial_transports(Serial);
  // while(rmw_uros_ping_agent(100, 1) != RMW_RET_OK){
  //   delay(100);
  // }
  Serial.println("Connected");

  

  //Starting I2C and We're checking that the is2c bus is returns something that means it works
  Wire.begin();

  if (!mpu.begin()) {
    while (true) {
      Serial.println("Failed to find MPU6050");
      delay(1000);
    }
  }

  // Optional sensor config
  //we're writing to the internal config registers of i2C 
  //we can make the snesor more sensative but thta makes it so that it could saturate higher numbers 
  //if its too high then we could also cut lower viberstaions 
  //our bandwith is from 260hz to 5hz the lower hte smoother but slower overall
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // accolcator wires for malloc and free 
  //and support init is where we make the connection so that that happens 
  //support init initalizes the node and supporing struct
  
  allocator = rcl_get_default_allocator();
  //  (&SuppAddr, number of args in main, array of args in mai, allocator)
  rcl_ret_t supp =  rclc_support_init(&support, 0, NULL, &allocator);
  if(supp != RCL_RET_OK){
    Serial.println("Support initalize error");
  }
  //(&Nodename, "Namespace of node", support object) //can check for error 
  rcl_ret_t node_check = rclc_node_init_default(&node, "esp32_mpu6050_node", "", &support);
  if(node_check != RCL_RET_OK){
    Serial.println("Node initalize error");
  }
  //(&publisher, &nodename, msgtype, nameofpublishedtopic )
  rcl_ret_t publish_check = rclc_publisher_init_default(
    &imu_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    "/imu/data"
  );

  // if(publish_check != RCL_RET_OK){
  //   Serial.println("pub init error");
  // }


  // rcl_ret_t kalamcheck = rclc_publisher_init_default(&Kalam_filter, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu/filtered");
  // if(kalamcheck != RCL_RET_OK){
  //   Serial.println("Filter error");
  // }
// rclc_publisher_init_default(&Kalam_filter, &node,ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),"/imu/filtered");
  rcl_ret_t kalamcheck = rclc_publisher_init_default(&Kalam_filter, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "/imu/filtered");
  if (kalamcheck != RCL_RET_OK) {
      Serial.println("Kalam_filter init error");  
  }

//We're preparing our imu_msg struct for use so we can start writing data to it
  //initazing imu_msg so it would be sensor_msgs/msg/Imu so we can use it as a vaild ros2 msg so we clear and init
  sensor_msgs__msg__Imu__init(&imu_msg);
  //Change this 
  geometry_msgs__msg__Vector3__init(&filtered_msg);  
  
  if(publish_check != RCL_RET_OK){
    Serial.println("Publish initalize error");
  }


  
//   // We do not have orientation yet
//   //this is to signal we an invaild orientation of data 
//   //this is so that we know at the start that the data is not yet vaild 
  imu_msg.orientation_covariance[0] = -1.0;

//   // Rough example covariances; can be tuned later
//   imu_msg.angular_velocity_covariance[0] = 0.02;
//   imu_msg.angular_velocity_covariance[4] = 0.02;
//   imu_msg.angular_velocity_covariance[8] = 0.02;

//   imu_msg.linear_acceleration_covariance[0] = 0.04;
//   imu_msg.linear_acceleration_covariance[4] = 0.04;
//   imu_msg.linear_acceleration_covariance[8] = 0.04;

//We seed the filter with an inital reading reading
sensors_event_t a0, g0, temp0;
mpu.getEvent(&a0, &g0, &temp0);

kalamPitch.angle = atan2f(a0.acceleration.y, a0.acceleration.z) * RAD_TO_DEG;
kalamRoll.angle = atan2f(a0.acceleration.x, a0.acceleration.z) * RAD_TO_DEG;

lasttime = micros();

pitchOffset = kalamPitch.angle;
rollOffset  = kalamRoll.angle;
}

// }
void loop() {

  unsigned long now = micros();

  // float dt = (now - lasttime)/ 10000 converting to seconds;
  //w * dt only produces degrees when dt is in seconds 
  //microros() counts the ms so we diveded 1m to convert to seconds
  float dt = (now - lasttime) /1000000.0f; 
  lasttime = now;


  //our sensor variables these of are type sensor_event_t which is what reads from the sensor
  //A accelerometer data
  //g gyroscope data
  //Temp data
  sensors_event_t a, g, temp;
  //getevent is get the data from the sensor read and give that to the accel, gyro and temp addresses
  //this passes throuhg these adress and allows getEvent() to modify them directly
  mpu.getEvent(&a, &g, &temp);

  //the atans2f takes the tilt angle by seeing how gravity projects onto each axis 
  //at rest the accelerometer then only sees g when tilted, so g splits across the axes - atans2 recovered the angle 
  //returns radians by multi rad to deg so 
  float accelAngelx = atan2f(a.acceleration.y, a.acceleration.z) * RAD_TO_DEG; 
  //FIX Y AXIS
  float accelAngely = atan2f(-a.acceleration.x, a.acceleration.z) * RAD_TO_DEG;
  // float accelAnglez = atan2f(a.acceleration)
  /*gyro output are converted to degs so that it can have the same units are our accel angels*/
  float gpitchrate = g.gyro.x * RAD_TO_DEG;
  float gyroRollRate = g.gyro.y * RAD_TO_DEG;
  //we run the filter on the pitch, accel, and rate for our gydro
  float filteredPitch = KalamFilter(kalamPitch, accelAngelx, gpitchrate, dt);
  float filtedRoll = KalamFilter(kalamRoll, accelAngely, gyroRollRate, dt);

  //then we set the data form the accelerameter into its struct section of x y z 
  //we then fill the linear accel data onto our ros message with our data of our module
  imu_msg.linear_acceleration.x = a.acceleration.x;
  imu_msg.linear_acceleration.y = a.acceleration.y;
  imu_msg.linear_acceleration.z = a.acceleration.z;
  //same thing here we're filling the angular data with our data from the IMU
  imu_msg.angular_velocity.x = g.gyro.x;
  imu_msg.angular_velocity.y = g.gyro.y;
  imu_msg.angular_velocity.z = g.gyro.z;
  // imu_msg.orientation.x = g.gyro.x;
  // imu_msg.orientation.y = g.gyro.y;
  // imu_msg.orientation.z = g.gyro.z;

  //we're not readding orientatoin so we dont ned this 
  // Leave orientation blank / unavailable
  imu_msg.orientation.x = 0.0;
  imu_msg.orientation.y = 0.0;
  imu_msg.orientation.z = 0.0;
  imu_msg.orientation.w = 0.0;


  // filtered_msg.x = filteredPitch;
  // filtered_msg.y = filtedRoll;
  // filtered_msg.z = 0.0f;

  filtered_msg.x = filteredPitch - pitchOffset;   // now reads 0° at rest
  filtered_msg.y = filtedRoll - rollOffset;     // now reads 0° at rest
  filtered_msg.z = 0.0f;
  //We publishthe message thorugh rcl_publish
  //The imu_publisher is the object 
  //imu_msg it the actual message wichi has linear angular and orientatoin
  rcl_ret_t pub = rcl_publish(&imu_publisher, &imu_msg, NULL);
  if(pub != RCL_RET_OK){
    Serial.println("Publishing error");
    // Serial.println("Message workipiong");
  }

  rcl_publish(&Kalam_filter, &filtered_msg, NULL);

  // rcl_ret_t kpub = rcl_publish(&Kalam_filter, &filtered_imu_msg, NULL);
  // if(kpub != RCL_RET_OK){
  //   Serial.println("Kalam filter publihsing errrr");
  // }
  //~29HZ no delay 
}