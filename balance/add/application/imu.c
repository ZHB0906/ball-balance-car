 #include "imu.h"
 #include "jy901s.h"
 #include "usart.h"

 gyro_param_t gyro_param = {0};
 //int8_t data_ret=0;
 //int8_t mpu=0;
 //int8_t dmp=0;

 void imu_task(void const * argument)
 {
   (void)argument;

 //        mpu=MPU_Init();    
 //        dmp=mpu_dmp_init();
 ////    if (mpu_dmp_init() != 0)
 ////    {
 ////        // ??????????????????
 ////        Error_Handler();
 ////    }
    
     jy901s_init(&huart2);

   for(;;)
   {
 //    mpu_dmp_get_data(&gyro_param.pitch,&gyro_param.roll,&gyro_param.yaw);
 //	MPU_Get_Gyroscope(&gyro_param.gyro_x,&gyro_param.gyro_y,&gyro_param.gyro_z);
 //	MPU_Get_Accelerometer(&gyro_param.aacx,&gyro_param.aacy,&gyro_param.aacz);
      
     gyro_param.pitch = jy901s_get_pitch();
     gyro_param.roll = jy901s_get_roll();
     gyro_param.yaw = jy901s_get_yaw();

     osDelay(10);
   }
 }
