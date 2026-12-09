#ifndef INC_LCD_I2C_H_
#define INC_LCD_I2C_H_

#include "stm32f4xx_hal.h" // Ajuste conforme a sua família (ex: stm32f1xx_hal.h, stm32g4xx_hal.h)

// Altere o endereço I2C se necessário (geralmente 0x27 ou 0x3F deslocado para a esquerda)
#define LCD_I2C_SLAVE_ADDRESS (0x27 << 1)

void lcd_init(I2C_HandleTypeDef *hi2c);
void lcd_send_cmd(char cmd);
void lcd_send_data(char data);
void lcd_clear(void);
void lcd_put_cur(int row, int col);
void lcd_send_string(char *str);
void lcd_clear_line(int row);

#endif /* INC_LCD_I2C_H_ */
