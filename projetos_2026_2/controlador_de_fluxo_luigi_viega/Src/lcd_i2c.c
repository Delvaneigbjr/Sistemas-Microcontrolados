#include "lcd_i2c.h"

static I2C_HandleTypeDef *lcd_hi2c;

static void lcd_send(char data, int flags) {
    HAL_StatusTypeDef res;
    uint8_t up, low;
    uint8_t data_t[4];

    up = (data & 0xf0);
    low = ((data << 4) & 0xf0);

    // Bit 3 (0x08) liga o backlight, Bit 2 (0x04) é o Enable (EN), Bit 0 (0x01) é o Register Select (RS)
    data_t[0] = up | flags | 0x0C;   // en=1, rs=flags
    data_t[1] = up | flags | 0x08;   // en=0, rs=flags
    data_t[2] = low | flags | 0x0C;  // en=1, rs=flags
    data_t[3] = low | flags | 0x08;  // en=0, rs=flags

    HAL_I2C_Master_Transmit(lcd_hi2c, LCD_I2C_SLAVE_ADDRESS, (uint8_t *) data_t, 4, 100);
}

void lcd_send_cmd(char cmd) {
    lcd_send(cmd, 0x00);
}

void lcd_send_data(char data) {
    lcd_send(data, 0x01);
}

void lcd_clear(void) {
    lcd_send_cmd(0x01);
    HAL_Delay(2);
}
void lcd_clear_line(int row) {
    lcd_put_cur(row, 0);
    // Para LCD 16x02 (envia 16 espaços)
    lcd_send_string("                ");
    // Reposiciona o cursor no início da linha
    lcd_put_cur(row, 0);
}

void lcd_put_cur(int row, int col) {
    switch (row) {
        case 0:
            col |= 0x80;
            break;
        case 1:
            col |= 0xC0;
            break;
    }
    lcd_send_cmd(col);
}

void lcd_init(I2C_HandleTypeDef *hi2c) {
    lcd_hi2c = hi2c;

    // Inicialização do LCD em modo 4-bits
    HAL_Delay(50);
    lcd_send_cmd(0x30);
    HAL_Delay(5);
    lcd_send_cmd(0x30);
    HAL_Delay(1);
    lcd_send_cmd(0x30);
    HAL_Delay(10);
    lcd_send_cmd(0x20); // Liga modo 4-bits
    HAL_Delay(10);

    // Configuração do ecrã
    lcd_send_cmd(0x28); // 2 linhas, matriz 5x8
    HAL_Delay(1);
    lcd_send_cmd(0x08); // Ecrã desligado
    HAL_Delay(1);
    lcd_send_cmd(0x01); // Limpa ecrã
    HAL_Delay(2);
    lcd_send_cmd(0x06); // Mover cursor para a direita
    HAL_Delay(1);
    lcd_send_cmd(0x0C); // Ecrã ligado, cursor desligado
}

void lcd_send_string(char *str) {
    while (*str) lcd_send_data(*str++);
}
