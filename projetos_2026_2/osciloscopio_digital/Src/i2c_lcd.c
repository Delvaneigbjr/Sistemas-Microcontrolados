#include "i2c_lcd.h"

// Definicoes de bits do adaptador I2C PCF8574
#define LCD_BACKLIGHT 0x08
#define LCD_ENABLE    0x04
#define LCD_RS        0x01

// Envia meio byte (nibble) para o LCD via I2C
static void lcd_write_nibble(I2C_LCD_HandleTypeDef *lcd, uint8_t nibble, uint8_t rs)
{
    uint8_t data = (nibble & 0xF0) | LCD_BACKLIGHT | (rs ? LCD_RS : 0);
    uint8_t data_en = data | LCD_ENABLE;

    HAL_I2C_Master_Transmit(lcd->hi2c, lcd->address, &data_en, 1, 100);
    HAL_Delay(1);
    HAL_I2C_Master_Transmit(lcd->hi2c, lcd->address, &data, 1, 100);
    HAL_Delay(1);
}

// Envia um comando para o LCD
void lcd_send_cmd(I2C_LCD_HandleTypeDef *lcd, char cmd)
{
    lcd_write_nibble(lcd, cmd & 0xF0, 0);
    lcd_write_nibble(lcd, (cmd << 4) & 0xF0, 0);
}

// Envia um caractere de dados para o LCD
void lcd_send_data(I2C_LCD_HandleTypeDef *lcd, char data)
{
    lcd_write_nibble(lcd, data & 0xF0, 1);
    lcd_write_nibble(lcd, (data << 4) & 0xF0, 1);
}

// Inicializa o display LCD no modo 4 bits
void lcd_init(I2C_LCD_HandleTypeDef *lcd)
{
    HAL_Delay(50); // Aguarda estabilização da alimentação

    // Sequencia de inicializacao padrao HD44780
    lcd_write_nibble(lcd, 0x30, 0);
    HAL_Delay(5);
    lcd_write_nibble(lcd, 0x30, 0);
    HAL_Delay(1);
    lcd_write_nibble(lcd, 0x30, 0);
    HAL_Delay(10);
    lcd_write_nibble(lcd, 0x20, 0); // Seleciona modo 4 bits
    HAL_Delay(10);

    lcd_send_cmd(lcd, 0x28); // 2 linhas, matriz 5x8
    HAL_Delay(1);
    lcd_send_cmd(lcd, 0x0C); // Display ligado, cursor desligado
    HAL_Delay(1);
    lcd_send_cmd(lcd, 0x01); // Limpa o display
    HAL_Delay(2);
    lcd_send_cmd(lcd, 0x06); // Modo de incremento automatico
    HAL_Delay(1);
}

// Escreve um unico caractere
void lcd_putchar(I2C_LCD_HandleTypeDef *lcd, char ch)
{
    lcd_send_data(lcd, ch);
}

// Escreve uma string completa no LCD
void lcd_puts(I2C_LCD_HandleTypeDef *lcd, char *str)
{
    while (*str)
    {
        lcd_send_data(lcd, *str++);
    }
}

// Posiciona o cursor (coluna: 0-15, linha: 0-1)
void lcd_gotoxy(I2C_LCD_HandleTypeDef *lcd, int col, int row)
{
    uint8_t pos = (row == 0) ? (0x80 + col) : (0xC0 + col);
    lcd_send_cmd(lcd, pos);
}

// Limpa o visor do LCD
void lcd_clear(I2C_LCD_HandleTypeDef *lcd)
{
    lcd_send_cmd(lcd, 0x01);
    HAL_Delay(2);
}
