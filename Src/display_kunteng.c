/*
 * display_kunteng.c
 *
 *  Created on: 25.09.2019
 *      Author: Admin
 */

#include "main.h"
#include "display_kunteng.h"
#include "stm32f1xx_hal.h"
#include "eeprom.h"

static uint8_t ui8_tx_buffer[12];
uint8_t ui8_j;
uint8_t ui8_crc;
uint8_t ui8_last_XOR;
uint16_t ui16_wheel_period_ms =4500;
uint32_t ui32_battery_volts= 36;
uint8_t ui8_battery_soc = 12;
uint8_t ui16_error;
static uint8_t ui8_rx_buffer[13];
uint8_t ui8_rx_initial_buffer[13];
// Circular RX: this LCD5 sends the 13-byte frame and then one extra 0x14.
// A 13-byte DMA window loses the frame start before the UART idle check.
#define KT_RX_BUFF 32
static uint8_t ui8_rx_ring[KT_RX_BUFF];
uint8_t ui8_rx_buffer_counter = 0;
uint8_t ui8_byte_received;
uint8_t ui8_moving_indication = 0;
uint8_t ui8_UARTCounter = 0;
uint8_t ui8_msg_received=0;
int16_t i16_eeprom_temp=0;
uint8_t ui8_gear_ratio = 0; //RS.gear_ratio, set in kunteng_init()

volatile struc_lcd_configuration_variables lcd_configuration_variables;

extern UART_HandleTypeDef huart1;
void check_recent(void);

void kunteng_init()
{
    ui8_gear_ratio = RS.gear_ratio;

    if (HAL_UART_Receive_DMA(&huart1, ui8_rx_ring, KT_RX_BUFF) != HAL_OK)
     {
 	   Error_Handler();
     }

    EE_ReadVariable(EEPROM_KT_B0_B3, &i16_eeprom_temp);
    ui8_rx_buffer[0] = i16_eeprom_temp>>8;
    ui8_rx_initial_buffer[0] = i16_eeprom_temp>>8;
    ui8_rx_buffer[3] = i16_eeprom_temp &0xFF;
    ui8_rx_initial_buffer[3] = i16_eeprom_temp &0xFF;

    EE_ReadVariable(EEPROM_KT_B2_B4, &i16_eeprom_temp);
    ui8_rx_buffer[2] = i16_eeprom_temp>>8;
    ui8_rx_initial_buffer[2] = i16_eeprom_temp>>8;
    ui8_rx_buffer[4] = i16_eeprom_temp &0xFF;
    ui8_rx_initial_buffer[4] = i16_eeprom_temp &0xFF;

    EE_ReadVariable(EEPROM_KT_B6_B7, &i16_eeprom_temp);
    ui8_rx_buffer[6] = i16_eeprom_temp>>8;
    ui8_rx_initial_buffer[6] = i16_eeprom_temp>>8;
    ui8_rx_buffer[7] = i16_eeprom_temp &0xFF;
    ui8_rx_initial_buffer[7] = i16_eeprom_temp &0xFF;

    EE_ReadVariable(EEPROM_KT_B8_B9, &i16_eeprom_temp);
    ui8_rx_buffer[8] = i16_eeprom_temp>>8;
    ui8_rx_initial_buffer[8] = i16_eeprom_temp>>8;
    ui8_rx_buffer[9] = i16_eeprom_temp &0xFF;
    ui8_rx_initial_buffer[9] = i16_eeprom_temp &0xFF;

    EE_ReadVariable(EEPROM_KT_B1_B10, &i16_eeprom_temp);
    ui8_rx_buffer[1] = i16_eeprom_temp>>8;
    ui8_rx_initial_buffer[1] = i16_eeprom_temp>>8;
    ui8_rx_buffer[10] = i16_eeprom_temp &0xFF;
    ui8_rx_initial_buffer[10] = i16_eeprom_temp &0xFF;

    ui8_crc = 0;

    for (ui8_j = 0; ui8_j <= 12; ui8_j++)
    {
      if (ui8_j == 5) continue; // don't xor B5 (B7 in our case)
      ui8_crc ^= ui8_rx_buffer[ui8_j];
    }
    ui8_crc ^=10; //right XOR must be pasted here!!!
    ui8_rx_buffer [5]=ui8_crc;
    ui8_rx_buffer[11]=0x37;
    ui8_rx_buffer[12]=0x0E;

}

void display_update(MotorState_t* MS_U)
{

   // prepare moving indication info
  ui8_moving_indication = 0;
if (!HAL_GPIO_ReadPin(Brake_GPIO_Port, Brake_Pin)) { ui8_moving_indication |= (1 << 5); }
  //if (ebike_app_cruise_control_is_set ()) { ui8_moving_indication |= (1 << 3); }
  if (throttle_is_set ()) { ui8_moving_indication |= (1 << 1); }
  //if (pas_is_set ()) { ui8_moving_indication |= (1 << 4); }


  // battery bars (16 = 4 bars ... 4 = 1 bar, 3 = empty, 1 = empty blinking) from the battery voltage in mV and
  // the levels of the settings (mV x 10), 0.5 V hysteresis, only while little current flows (no voltage sag).
  // ui32_battery_volts was never updated (always 36) and the levels were cut to 16 bits: the display always
  // showed an empty, blinking battery.
  ui32_battery_volts = (uint32_t) MS_U->Voltage * CAL_V;
  if(MS_U->Battery_Current<500){
	  uint32_t l1 = RS.battery_level[1] / 10, l2 = RS.battery_level[2] / 10, l3 = RS.battery_level[3] / 10;
	  if (ui32_battery_volts > l3 + 500) ui8_battery_soc = 16;                                   // 4 bars
	  else if (ui32_battery_volts > l3 && ui8_battery_soc != 12) ui8_battery_soc = 16;          // 4 bars, hysteresis
	  else if (ui32_battery_volts > l2 + 500) ui8_battery_soc = 12;                              // 3 bars
	  else if (ui32_battery_volts > l2 && ui8_battery_soc != 8) ui8_battery_soc = 12;
	  else if (ui32_battery_volts > l1 + 500) ui8_battery_soc = 8;                               // 2 bars
	  else if (ui32_battery_volts > l1 && ui8_battery_soc != 4) ui8_battery_soc = 8;
	  else if (ui32_battery_volts > (uint32_t) RS.battery_level[0] / 10) ui8_battery_soc = 4;    // 1 bar
	  else if (ui32_battery_volts > (uint32_t) RS.battery_voltage_min) ui8_battery_soc = 3;     // empty
	  else ui8_battery_soc = 1;                                                                  // below the cutoff
  }
  //ui16_wheel_period_ms = (MS_U->Speed*RS.pulses_per_revolution)>>3; //for External speedsensor
  ui16_wheel_period_ms= ((MS_U->Speed)*6*(ui8_gear_ratio/2)/500);
  //ui16_wheel_period_ms= ((MS_U->Speed)*6*RS.gear_ratio/500); //*6 because 6 hall interrupts per revolution, /500 because of 500 kHz timer setting
  ui8_tx_buffer [0] =  65;
  // B1: battery level
  ui8_tx_buffer [1] = ui8_battery_soc;
  // B2: 24V controller
  ui8_tx_buffer [2] = (uint8_t) COMMUNICATIONS_BATTERY_VOLTAGE;
  // B3: speed, wheel rotation period, ms; period(ms)=B3*256+B4;
  ui8_tx_buffer [3] = (ui16_wheel_period_ms >> 8) & 0xff;
  ui8_tx_buffer [4] = (ui16_wheel_period_ms) & 0xff;



  // B5: error info display
  ui8_tx_buffer [5] = ui16_error;
  // B6: CRC: xor B1,B2,B3,B4,B5,B7,B8,B9,B10,B11
  // 0 value so no effect on xor operation for now
  ui8_tx_buffer [6] = 0;
  // B7: moving mode indication, bit
  // throttle: 2
  ui8_tx_buffer [7] = ui8_moving_indication;
  // B8: 4x controller current
  // Vbat = 30V:
  // - B8 = 255, LCD shows 1912 watts
  // - B8 = 250, LCD shows 1875 watts
  // - B8 = 100, LCD shows 750 watts
  // each unit of B8 = 0.25A


  //ui8_tx_buffer [8] =  (uint8_t)(((ui16_BatteryCurrent-ui16_current_cal_b+1)<<2)/current_cal_a);
  ui8_tx_buffer [8] = (uint8_t)(MS_U->Battery_Current/250);
  // B9: motor temperature
  ui8_tx_buffer [9] = MS_U->Temperature-15; //according to documentation at endless sphere	
  // B10 and B11: 0
  ui8_tx_buffer [10] = 0;
  ui8_tx_buffer [11] = 0;

  // calculate CRC xor
  ui8_crc = 0;
  for (ui8_j = 1; ui8_j <= 11; ui8_j++)
  {
    ui8_crc ^= ui8_tx_buffer[ui8_j];
  }
  ui8_tx_buffer [6] = ui8_crc;

  // send the package over UART
  HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&ui8_tx_buffer, 12);
}

/********************************************************************************************/
 // Process received package from the LCD
 //

 // see if we have a received package to be processed
static uint8_t kt_crc(void)
{
	uint8_t crc = 0;
	for (ui8_j = 0; ui8_j <= 12; ui8_j++)
	{
		if (ui8_j == 5) continue; // don't xor B5
		crc ^= ui8_rx_buffer[ui8_j];
	}
	return crc;
}

static uint8_t kt_frame_ok(void)
{
	uint8_t crc;
	// 0x32/0x37 are the usual LCD3/LCD5 markers. This LCD5 ends the frame with 0x14 0x0E.
	if (ui8_rx_buffer[12] != 0x0E) return 0;
	if (ui8_rx_buffer[11] != 0x32 && ui8_rx_buffer[11] != 0x37 && ui8_rx_buffer[11] != 0x14) return 0;
	crc = kt_crc();
	if ((crc ^ 10) == ui8_rx_buffer[5]) return 1; // some LCD5
	if ((crc ^ 2) == ui8_rx_buffer[5]) return 1;  // LCD5
	if ((crc ^ ui8_last_XOR) == ui8_rx_buffer[5]) return 1;
	for (ui8_j = 0; ui8_j <= 50; ui8_j++)
	{
		if ((crc ^ ui8_j) == ui8_rx_buffer[5]) ui8_last_XOR = ui8_j;
	}
	return 0;
}

static uint8_t kt_take_frame(void)
{
	uint8_t head = (uint8_t)(KT_RX_BUFF - DMA1_Channel5->CNDTR) & (KT_RX_BUFF - 1);
	uint8_t back;
	// Newest 13 bytes, or the 13 bytes before one trailing byte.
	for (back = 0; back <= 1; back++)
	{
		uint8_t end = (uint8_t)(head - back) & (KT_RX_BUFF - 1);
		uint8_t i;
		for (i = 0; i < 13; i++)
			ui8_rx_buffer[i] = ui8_rx_ring[(uint8_t)(end - 13 + i) & (KT_RX_BUFF - 1)];
		if (kt_frame_ok()) return 1;
	}
	return 0;
}

void check_message(MotorState_t* MS_D, MotorParams_t* MP_D)
 {
  //printf("Byte recieved \r\n");
  // validation of the package data
   if (!kt_take_frame()) return;

   ui8_crc = kt_crc();

   // check if end of message is OK
   if((ui8_rx_buffer[11]==0x32||ui8_rx_buffer[11]==0x37||ui8_rx_buffer[11]==0x14) && ui8_rx_buffer[12]==0x0E ){
	   // check if CRC is ok
   if (((ui8_crc ^ 10) == ui8_rx_buffer [5]) 	|| // some versions of CRC LCD5 (??)
	((ui8_crc ^ 2) == ui8_rx_buffer [5]) 	|| // LCD5
	((ui8_crc ^ ui8_last_XOR) == ui8_rx_buffer [5])
	)
   { //printf("message valid \r\n");
     lcd_configuration_variables.ui8_assist_level = ui8_rx_buffer [1] & 7;
     lcd_configuration_variables.ui8_light = ui8_rx_buffer [1]>>7 & 1;
     lcd_configuration_variables.ui8_motor_characteristic = ui8_rx_buffer [3];
     lcd_configuration_variables.ui8_wheel_size = ((ui8_rx_buffer [4] & 192) >> 6) | ((ui8_rx_buffer [2] & 7) << 2);
     lcd_configuration_variables.ui8_max_speed = (10 + ((ui8_rx_buffer [2] & 248) >> 3)) | (ui8_rx_buffer [4] & 32);
     lcd_configuration_variables.ui8_power_assist_control_mode = ui8_rx_buffer [4] & 8;
     lcd_configuration_variables.ui8_controller_max_current = (ui8_rx_buffer [7] & 15);
     MS_D->assist_level = lcd_configuration_variables.ui8_assist_level;
     MP_D->speedLimit = lcd_configuration_variables.ui8_max_speed;

		lcd_configuration_variables.ui8_p1 = ui8_rx_buffer[3];
		lcd_configuration_variables.ui8_p2 = ui8_rx_buffer[4] & 0x07;
		lcd_configuration_variables.ui8_p3 = ui8_rx_buffer[4] & 0x08;
		lcd_configuration_variables.ui8_p4 = ui8_rx_buffer[4] & 0x10;
		lcd_configuration_variables.ui8_p5 = ui8_rx_buffer[0];

		lcd_configuration_variables.ui8_c1 = (ui8_rx_buffer[6] & 0x38) >> 3;
		lcd_configuration_variables.ui8_c2 = (ui8_rx_buffer[6] & 0x37);
		lcd_configuration_variables.ui8_c4 = (ui8_rx_buffer[8] & 0xE0) >> 5;
		lcd_configuration_variables.ui8_c5 = (ui8_rx_buffer[7] & 0x0F);
		lcd_configuration_variables.ui8_c12 = (ui8_rx_buffer[9] & 0x0F);
		lcd_configuration_variables.ui8_c13 = (ui8_rx_buffer[10] & 0x1C) >> 2;
		lcd_configuration_variables.ui8_c14 = (ui8_rx_buffer[7] & 0x60) >> 5;
		if(lcd_configuration_variables.ui8_p1 != ui8_gear_ratio){
				    	 ui8_gear_ratio=lcd_configuration_variables.ui8_p1;
				     }

     if(lcd_configuration_variables.ui8_light){
    	 HAL_GPIO_WritePin(LIGHT_GPIO_Port, LIGHT_Pin, GPIO_PIN_SET);
    	 HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
     }
     else{
    	 HAL_GPIO_WritePin(LIGHT_GPIO_Port, LIGHT_Pin, GPIO_PIN_RESET);
    	 HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
     }

     display_update(MS_D);
     check_recent(); //byte 1 contains the PAS level, that may be changed quite often. Better run only at system shutdown, due to limited possible write cycles to flash
   }//end CRC OK
   }// end EOT OK
 }

//check if differences between initial values and recent values, store to emulated EEPROM if necessary
/*
EEPROM_KT_B0_B3
EEPROM_KT_B2_B4
EEPROM_KT_B6_B7
EEPROM_KT_B8_B9
EEPROM_KT_B1_B10
*/
//byte 1 contains the PAS level, that may be changed quite often. Better run only at system shutdown.
void check_recent(void){

	if(ui8_rx_buffer[0]!=ui8_rx_initial_buffer[0] || ui8_rx_buffer[3]!=ui8_rx_initial_buffer[3] ){
	    HAL_FLASH_Unlock();
	    EE_WriteVariable(EEPROM_KT_B0_B3,ui8_rx_buffer[0]<<8 | ui8_rx_buffer[3] );
	    HAL_FLASH_Lock();
	    ui8_rx_initial_buffer[0]=ui8_rx_buffer[0];
	    ui8_rx_initial_buffer[3]=ui8_rx_buffer[3];
	}

	if(ui8_rx_buffer[2]!=ui8_rx_initial_buffer[2] || ui8_rx_buffer[4]!=ui8_rx_initial_buffer[4] ){
	    HAL_FLASH_Unlock();
	    EE_WriteVariable(EEPROM_KT_B2_B4,ui8_rx_buffer[2]<<8 | ui8_rx_buffer[4] );
	    HAL_FLASH_Lock();
	    ui8_rx_initial_buffer[2]=ui8_rx_buffer[2];
	    ui8_rx_initial_buffer[4]=ui8_rx_buffer[4];
	}

	if(ui8_rx_buffer[6]!=ui8_rx_initial_buffer[6] || ui8_rx_buffer[7]!=ui8_rx_initial_buffer[7] ){
	    HAL_FLASH_Unlock();
	    EE_WriteVariable(EEPROM_KT_B6_B7,ui8_rx_buffer[6]<<8 | ui8_rx_buffer[7] );
	    HAL_FLASH_Lock();
	    ui8_rx_initial_buffer[6]=ui8_rx_buffer[6];
	    ui8_rx_initial_buffer[7]=ui8_rx_buffer[7];
	}

	if(ui8_rx_buffer[8]!=ui8_rx_initial_buffer[8] || ui8_rx_buffer[9]!=ui8_rx_initial_buffer[9] ){
	    HAL_FLASH_Unlock();
	    EE_WriteVariable(EEPROM_KT_B8_B9,ui8_rx_buffer[8]<<8 | ui8_rx_buffer[9] );
	    HAL_FLASH_Lock();
	    ui8_rx_initial_buffer[8]=ui8_rx_buffer[8];
	    ui8_rx_initial_buffer[9]=ui8_rx_buffer[9];
	}
//only check Byte 10
	if( ui8_rx_buffer[10]!=ui8_rx_initial_buffer[10] ){
	    HAL_FLASH_Unlock();
	    EE_WriteVariable(EEPROM_KT_B1_B10,ui8_rx_buffer[1]<<8 | ui8_rx_buffer[10] );
	    HAL_FLASH_Lock();
	    ui8_rx_initial_buffer[1]=ui8_rx_buffer[1];
	    ui8_rx_initial_buffer[10]=ui8_rx_buffer[10];
	}


}
