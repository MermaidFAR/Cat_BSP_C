#include "erictool.h"
#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef uart;
static Struct_UART_Manage_Object port = {&uart};
static uint32_t interrupt_mask;
static uint8_t frame[ERICTOOL_TX_BUFFER_SIZE];
static uint16_t frame_length;
static int failures;

static void check(bool condition, const char *message)
{
    if (!condition)
    {
        fprintf(stderr, "FAIL %s\n", message);
        ++failures;
    }
}

uint32_t SYS_Enter_Critical(void)
{
    const uint32_t saved = interrupt_mask;
    interrupt_mask = 1;
    return saved;
}

void SYS_Exit_Critical(uint32_t saved)
{
    interrupt_mask = saved;
}

Struct_UART_Manage_Object *UART_Get_Manage_Object(const UART_HandleTypeDef *handle)
{
    return handle == &uart ? &port : NULL;
}

uint8_t USB_Transmit_Data(uint8_t *data, uint16_t length)
{
    check(length <= sizeof(frame), "bounded frame");
    if (length > sizeof(frame))
        return 1;
    frame_length = length;
    memcpy(frame, data, length);
    return 0;
}

uint8_t UART_Transmit_Data(UART_HandleTypeDef *handle, uint8_t *data, uint16_t length)
{
    check(handle == &uart, "bound UART");
    return USB_Transmit_Data(data, length);
}

static void check_frame(float first, float second, uint32_t tail)
{
    check(frame_length == 2 * sizeof(float) + sizeof(tail), "two-channel frame length");
    check(memcmp(frame, &first, sizeof(first)) == 0 &&
              memcmp(frame + sizeof(first), &second, sizeof(second)) == 0 &&
              memcmp(frame + 2 * sizeof(float), &tail, sizeof(tail)) == 0,
          "wire values and tail");
}

int main(void)
{
    Struct_EricTool_USB usb = {0};
    Struct_EricTool_UART serial = {0};
    float x = 1.25f, y = -3.5f;
    const volatile float *channels[] = {&x, &y};
    EricTool_USB_Init(&usb, NULL);
    EricTool_USB_Set_Data(&usb, channels, 2);
    EricTool_USB_Set_Data_Variadic(&usb, ERICTOOL_MAX_CHANNELS + 1);
    check(EricTool_USB_TIM_1ms_Write_PeriodElapsedCallback(&usb) == 0, "USB submit");
    check_frame(x, y, ERICTOOL_DEFAULT_FRAME_TAIL);

    const char *names[] = {"speed"};
    Struct_EricTool_Config config;
    EricTool_Config_Default(&config);
    config.Rx_Variable_List = names;
    config.Rx_Variable_Num = 1;
    config.Frame_Tail = 0x12345678U;
    EricTool_UART_Init(&serial, &uart, &config);
    EricTool_UART_Set_Data_Variadic(&serial, 2, channels[1], channels[0]);
    x = 6.0f;
    check(EricTool_UART_TIM_1ms_Write_PeriodElapsedCallback(&serial) == 0, "UART submit");
    check_frame(y, x, config.Frame_Tail);

    const uint8_t command[] = {'s', 'p', 'e', 'e', 'd', ':', '-', '2', '.', '5', '#'};
    EricTool_UART_RxCpltCallback(&serial, command, sizeof(command));
    check(EricTool_UART_Get_Variable_Index(&serial) == 0 &&
              EricTool_UART_Get_Variable_Value(&serial) == -2.5f,
          "parse non-NUL-terminated command");
    EricTool_UART_RxCpltCallback(&serial, command, sizeof(command) - 1);
    check(EricTool_UART_Get_Variable_Index(&serial) == -1 &&
              EricTool_UART_Get_Variable_Value(&serial) == 0.0f,
          "missing delimiter inside declared extent");
    check(interrupt_mask == 0, "interrupt mask restored");
    return failures != 0;
}
