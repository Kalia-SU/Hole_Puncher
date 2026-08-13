#include "oled.h"

#include <stdbool.h>
#include <stdint.h>

#define REG32(address) (*(volatile uint32_t *)(uintptr_t)(address))

#define RCC_APB2ENR  REG32(0x40021018UL)
#define AFIO_MAPR    REG32(0x40010004UL)
#define GPIOB_CRL    REG32(0x40010C00UL)
#define GPIOB_BSRR   REG32(0x40010C10UL)
#define GPIOB_BRR    REG32(0x40010C14UL)

#define RCC_AFIOEN               (1UL << 0)
#define RCC_IOPBEN               (1UL << 3)
#define GPIO_OUTPUT_PP_2MHZ       0x2UL

#define LCD_WIDTH               160U
#define LCD_HEIGHT               80U
#define LCD_ROW_OFFSET           24U
#define LCD_TEXT_COLUMNS         26U

#define COLOR_BACKGROUND       0x0000U
#define COLOR_TEXT             0xFFFFU
#define COLOR_SELECTED         0x07FFU
#define COLOR_WARNING          0xF800U
#define COLOR_SUCCESS          0x07E0U

#if defined(__GNUC__)
#define OLED_UNUSED __attribute__((unused))
#else
#define OLED_UNUSED
#endif

extern volatile uint32_t g_millis;

static oled_config_t g_lcd_config;

static void gpiob_config_pin(uint32_t pin, uint32_t mode)
{
    const uint32_t shift = pin * 4U;

    GPIOB_CRL = (GPIOB_CRL & ~(0xFUL << shift)) | (mode << shift);
}

static void gpiob_write(uint32_t pin, bool high)
{
    if (high) {
        GPIOB_BSRR = 1UL << pin;
    } else {
        GPIOB_BRR = 1UL << pin;
    }
}

typedef struct {
    uint16_t code;
    const uint16_t *rows;
} cjk_glyph_t;
static const uint16_t glyph_6253[16] = { 0x0000U, 0x0000U, 0x0800U, 0x09FCU, 0x3E10U, 0x0810U, 0x0810U, 0x0A10U, 0x1C10U, 0x2810U, 0x0810U, 0x0810U, 0x0810U, 0x38F0U, 0x0000U, 0x0000U };
static const uint16_t glyph_5B54[16] = { 0x0000U, 0x0000U, 0x1F20U, 0x0320U, 0x0620U, 0x0420U, 0x0420U, 0x07A0U, 0x3C20U, 0x0420U, 0x0422U, 0x0422U, 0x0422U, 0x1C3CU, 0x0000U, 0x0000U };
static const uint16_t glyph_83DC[16] = { 0x0000U, 0x0000U, 0x0420U, 0x7FFEU, 0x0420U, 0x0078U, 0x3F80U, 0x1198U, 0x0830U, 0x7FFEU, 0x0540U, 0x1930U, 0x610EU, 0x0100U, 0x0000U, 0x0000U };
static const uint16_t glyph_5355[16] = { 0x0000U, 0x0000U, 0x0810U, 0x0660U, 0x1FF8U, 0x1088U, 0x1FF8U, 0x1088U, 0x1FF8U, 0x1088U, 0x0080U, 0x3FFCU, 0x0080U, 0x0080U, 0x0000U, 0x0000U };
static const uint16_t glyph_6570[16] = { 0x0000U, 0x0000U, 0x24A0U, 0x1720U, 0x7F7EU, 0x0C44U, 0x3EC4U, 0x65CCU, 0x0828U, 0x7F28U, 0x2110U, 0x1E38U, 0x1BCCU, 0x6186U, 0x0000U, 0x0000U };
static const uint16_t glyph_4E0B[16] = { 0x0000U, 0x0000U, 0x7FFEU, 0x0100U, 0x0100U, 0x0100U, 0x01C0U, 0x0160U, 0x0118U, 0x010CU, 0x0100U, 0x0100U, 0x0100U, 0x0100U, 0x0000U, 0x0000U };
static const uint16_t glyph_538B[16] = { 0x0000U, 0x0000U, 0x1FFEU, 0x1000U, 0x1040U, 0x1040U, 0x1040U, 0x17FCU, 0x1040U, 0x1050U, 0x1048U, 0x2044U, 0x2040U, 0x4FFEU, 0x0000U, 0x0000U };
static const uint16_t glyph_77ED[16] = { 0x0000U, 0x0000U, 0x23FEU, 0x2000U, 0x7C00U, 0x51FCU, 0x1104U, 0x7D04U, 0x11FCU, 0x1800U, 0x1D04U, 0x2488U, 0x2250U, 0x43FEU, 0x0000U, 0x0000U };
static const uint16_t glyph_6309[16] = { 0x0000U, 0x0000U, 0x1040U, 0x1020U, 0x13FCU, 0x7E04U, 0x1040U, 0x1880U, 0x33FCU, 0x5108U, 0x1318U, 0x10F0U, 0x10D8U, 0x7704U, 0x0000U, 0x0000U };
static const uint16_t glyph_52A0[16] = { 0x0000U, 0x0000U, 0x1000U, 0x1000U, 0x107CU, 0x7E44U, 0x1244U, 0x1244U, 0x1244U, 0x1244U, 0x1244U, 0x2244U, 0x227CU, 0x5E44U, 0x0000U, 0x0000U };
static const uint16_t glyph_53CC[16] = { 0x0000U, 0x0000U, 0x7EFCU, 0x0284U, 0x4284U, 0x2284U, 0x1448U, 0x1C48U, 0x0C58U, 0x0C30U, 0x1E30U, 0x1258U, 0x218CU, 0x4306U, 0x0000U, 0x0000U };
static const uint16_t glyph_51FB[16] = { 0x0000U, 0x0000U, 0x0100U, 0x0100U, 0x1FF8U, 0x0100U, 0x0100U, 0x3FFCU, 0x0100U, 0x1108U, 0x1108U, 0x1108U, 0x1FF8U, 0x0008U, 0x0000U, 0x0000U };
static const uint16_t glyph_51CF[16] = { 0x0000U, 0x0000U, 0x0028U, 0x4024U, 0x27FCU, 0x1420U, 0x07E4U, 0x1424U, 0x17E8U, 0x2658U, 0x27D0U, 0x6A34U, 0x4874U, 0x108CU, 0x0000U, 0x0000U };
static const uint16_t glyph_957F[16] = { 0x0000U, 0x0000U, 0x0808U, 0x0830U, 0x08C0U, 0x0B00U, 0x0800U, 0x3FFEU, 0x0880U, 0x0840U, 0x0820U, 0x0918U, 0x0E06U, 0x0800U, 0x0000U, 0x0000U };
static const uint16_t glyph_5207[16] = { 0x0000U, 0x0000U, 0x1000U, 0x13FCU, 0x1088U, 0x1688U, 0x7888U, 0x1088U, 0x1088U, 0x1288U, 0x1488U, 0x1908U, 0x2308U, 0x0678U, 0x0000U, 0x0000U };
static const uint16_t glyph_6362[16] = { 0x0000U, 0x0000U, 0x1040U, 0x10F8U, 0x7B18U, 0x1410U, 0x17FCU, 0x1A24U, 0x7224U, 0x1224U, 0x17FEU, 0x1060U, 0x1190U, 0x760EU, 0x0000U, 0x0000U };
static const uint16_t glyph_8D85[16] = { 0x0000U, 0x0000U, 0x09FCU, 0x0844U, 0x7E44U, 0x0884U, 0x0938U, 0x7E00U, 0x08FCU, 0x2884U, 0x2E84U, 0x28FCU, 0x5800U, 0x4FFEU, 0x0000U, 0x0000U };
static const uint16_t glyph_542F[16] = { 0x0000U, 0x0000U, 0x0180U, 0x1FFCU, 0x1004U, 0x1004U, 0x1FFCU, 0x1000U, 0x1000U, 0x17FCU, 0x1404U, 0x2404U, 0x27FCU, 0x4404U, 0x0000U, 0x0000U };
static const uint16_t glyph_52A8[16] = { 0x0000U, 0x0000U, 0x0020U, 0x1F20U, 0x0020U, 0x00FCU, 0x0024U, 0x3FA4U, 0x0824U, 0x0824U, 0x1244U, 0x1744U, 0x3984U, 0x011CU, 0x0000U, 0x0000U };
static const uint16_t glyph_8FD0[16] = { 0x0000U, 0x0000U, 0x23FCU, 0x1000U, 0x0800U, 0x07FEU, 0x7080U, 0x1110U, 0x1108U, 0x1208U, 0x13FCU, 0x1604U, 0x6800U, 0x47FEU, 0x0000U, 0x0000U };
static const uint16_t glyph_884C[16] = { 0x0000U, 0x0000U, 0x09FCU, 0x1000U, 0x2000U, 0x4400U, 0x0BFEU, 0x1010U, 0x3010U, 0x5010U, 0x1010U, 0x1010U, 0x1010U, 0x10F0U, 0x0000U, 0x0000U };
static const uint16_t glyph_7B2C[16] = { 0x0000U, 0x0000U, 0x1040U, 0x3F7CU, 0x28A0U, 0x4510U, 0x1FF8U, 0x0108U, 0x1FF8U, 0x3100U, 0x3FFCU, 0x0304U, 0x0D3CU, 0x7100U, 0x0000U, 0x0000U };
static const uint16_t glyph_7B49[16] = { 0x0000U, 0x0000U, 0x1820U, 0x1F7EU, 0x2CA0U, 0x4310U, 0x3FFCU, 0x0100U, 0x7FFEU, 0x0020U, 0x3FFEU, 0x0C20U, 0x0620U, 0x01E0U, 0x0000U, 0x0000U };
static const uint16_t glyph_5F85[16] = { 0x0000U, 0x0000U, 0x0840U, 0x13F8U, 0x2040U, 0x4840U, 0x17FCU, 0x3010U, 0x3010U, 0x57FCU, 0x1210U, 0x1110U, 0x1090U, 0x1070U, 0x0000U, 0x0000U };
static const uint16_t glyph_79BB[16] = { 0x0000U, 0x0000U, 0x0180U, 0x7FFCU, 0x0660U, 0x1188U, 0x1E68U, 0x1FF8U, 0x0100U, 0x3FF8U, 0x2448U, 0x2FE8U, 0x2008U, 0x2038U, 0x0000U, 0x0000U };
static const uint16_t glyph_5F00[16] = { 0x0000U, 0x0000U, 0x3FFCU, 0x0420U, 0x0420U, 0x0420U, 0x0420U, 0x7FFEU, 0x0420U, 0x0420U, 0x0420U, 0x0820U, 0x1820U, 0x3020U, 0x0000U, 0x0000U };
static const uint16_t glyph_5BFB[16] = { 0x0000U, 0x0000U, 0x3FF8U, 0x0008U, 0x1FF8U, 0x0008U, 0x3FF8U, 0x0008U, 0x0010U, 0x7FFEU, 0x0010U, 0x0C10U, 0x0610U, 0x00F0U, 0x0000U, 0x0000U };
static const uint16_t glyph_627E[16] = { 0x0000U, 0x0000U, 0x085CU, 0x0840U, 0x3E40U, 0x085EU, 0x0BE0U, 0x0844U, 0x0E48U, 0x3830U, 0x0862U, 0x08E2U, 0x0B12U, 0x380CU, 0x0000U, 0x0000U };
static const uint16_t glyph_5B9A[16] = { 0x0000U, 0x0000U, 0x0100U, 0x0180U, 0x3FFCU, 0x2004U, 0x0000U, 0x3FFEU, 0x0080U, 0x0880U, 0x08FCU, 0x1880U, 0x3C80U, 0x63FEU, 0x0000U, 0x0000U };
static const uint16_t glyph_4F4D[16] = { 0x0000U, 0x0000U, 0x0840U, 0x1820U, 0x17FEU, 0x1000U, 0x3204U, 0x7304U, 0x5108U, 0x1108U, 0x1088U, 0x1090U, 0x1010U, 0x17FEU, 0x0000U, 0x0000U };
static const uint16_t glyph_7535[16] = { 0x0000U, 0x0000U, 0x0100U, 0x0100U, 0x3FF8U, 0x2108U, 0x2108U, 0x3FF8U, 0x2108U, 0x2108U, 0x3FF8U, 0x2102U, 0x0102U, 0x01FCU, 0x0000U, 0x0000U };
static const uint16_t glyph_94BB[16] = { 0x0000U, 0x0000U, 0x1020U, 0x2020U, 0x3E20U, 0x403EU, 0x7C20U, 0x1020U, 0x11FCU, 0x7D04U, 0x1104U, 0x1104U, 0x15FCU, 0x1904U, 0x0000U, 0x0000U };
static const uint16_t glyph_5B8C[16] = { 0x0000U, 0x0000U, 0x0100U, 0x0080U, 0x3FFEU, 0x2002U, 0x2002U, 0x1FFCU, 0x0000U, 0x3FFEU, 0x0240U, 0x0642U, 0x0C42U, 0x307EU, 0x0000U, 0x0000U };
static const uint16_t glyph_6210[16] = { 0x0000U, 0x0000U, 0x0058U, 0x0044U, 0x1FFEU, 0x1040U, 0x1044U, 0x1F48U, 0x1148U, 0x1130U, 0x1132U, 0x2122U, 0x2F52U, 0x408CU, 0x0000U, 0x0000U };
static const uint16_t glyph_65B9[16] = { 0x0000U, 0x0000U, 0x0100U, 0x0080U, 0x7FFEU, 0x0400U, 0x0400U, 0x07F8U, 0x0408U, 0x0408U, 0x0808U, 0x1808U, 0x3018U, 0x61F0U, 0x0000U, 0x0000U };
static const uint16_t glyph_5411[16] = { 0x0000U, 0x0000U, 0x0200U, 0x0200U, 0x3FFCU, 0x2004U, 0x2004U, 0x27E4U, 0x2424U, 0x2424U, 0x27E4U, 0x2404U, 0x2004U, 0x203CU, 0x0000U, 0x0000U };
static const uint16_t glyph_53CD[16] = { 0x0000U, 0x0000U, 0x003CU, 0x1FC0U, 0x1000U, 0x1000U, 0x1FF8U, 0x1408U, 0x1610U, 0x1220U, 0x11E0U, 0x20C0U, 0x2330U, 0x5C0EU, 0x0000U, 0x0000U };
static const uint16_t glyph_8F6C[16] = { 0x0000U, 0x0000U, 0x0420U, 0x0820U, 0x3EFEU, 0x1040U, 0x15FEU, 0x2480U, 0x3E80U, 0x04FCU, 0x070CU, 0x3CD0U, 0x0470U, 0x0418U, 0x0000U, 0x0000U };
static const uint16_t glyph_6545[16] = { 0x0000U, 0x0000U, 0x0820U, 0x0820U, 0x7FFEU, 0x0844U, 0x08C4U, 0x0844U, 0x3F28U, 0x2128U, 0x2110U, 0x2138U, 0x3F6CU, 0x2086U, 0x0000U, 0x0000U };
static const uint16_t glyph_969C[16] = { 0x0000U, 0x0000U, 0x3C60U, 0x27FEU, 0x2888U, 0x2BFEU, 0x2904U, 0x29FCU, 0x2504U, 0x25FCU, 0x2524U, 0x3C20U, 0x23FEU, 0x2020U, 0x0000U, 0x0000U };
static const uint16_t glyph_65F6[16] = { 0x0000U, 0x0000U, 0x0008U, 0x3E08U, 0x2208U, 0x23FEU, 0x2208U, 0x3E88U, 0x2248U, 0x2248U, 0x2208U, 0x3E08U, 0x2208U, 0x0078U, 0x0000U, 0x0000U };
static const uint16_t glyph_6BEB[16] = { 0x0000U, 0x0000U, 0x0180U, 0x3FFCU, 0x0810U, 0x3FFCU, 0x2004U, 0x00F0U, 0x1F80U, 0x01F0U, 0x1F00U, 0x01FCU, 0x3F00U, 0x01FCU, 0x0000U, 0x0000U };
static const uint16_t glyph_79D2[16] = { 0x0000U, 0x0000U, 0x0C20U, 0x7020U, 0x10A8U, 0x11A4U, 0x7D22U, 0x1120U, 0x3A24U, 0x3428U, 0x5010U, 0x5020U, 0x10C0U, 0x1700U, 0x0000U, 0x0000U };
static const uint16_t glyph_91CA[16] = { 0x0000U, 0x0000U, 0x0FFCU, 0x7084U, 0x5248U, 0x3470U, 0x1078U, 0x7F86U, 0x1020U, 0x3CFCU, 0x3220U, 0x51FEU, 0x5020U, 0x1020U, 0x0000U, 0x0000U };
static const uint16_t glyph_653E[16] = { 0x0000U, 0x0000U, 0x0820U, 0x0460U, 0x0840U, 0x7EFEU, 0x1084U, 0x1184U, 0x1E48U, 0x1258U, 0x1230U, 0x2230U, 0x2268U, 0x4F86U, 0x0000U, 0x0000U };
static const uint16_t glyph_4F20[16] = { 0x0000U, 0x0000U, 0x0840U, 0x1BFCU, 0x1080U, 0x1080U, 0x37FEU, 0x7100U, 0x51FCU, 0x100CU, 0x1318U, 0x10F0U, 0x1030U, 0x1018U, 0x0000U, 0x0000U };
static const uint16_t glyph_611F[16] = { 0x0000U, 0x0000U, 0x0028U, 0x3FFEU, 0x2020U, 0x2FA4U, 0x2024U, 0x2F9AU, 0x6892U, 0x4FBCU, 0x2044U, 0x2594U, 0x4412U, 0x47E0U, 0x0000U, 0x0000U };
static const uint16_t glyph_5668[16] = { 0x0000U, 0x0000U, 0x3EF8U, 0x2288U, 0x3EF8U, 0x22C8U, 0x0130U, 0x3FFCU, 0x03C0U, 0x7C3CU, 0x3EF8U, 0x2288U, 0x3EF8U, 0x2288U, 0x0000U, 0x0000U };
static const uint16_t glyph_673A[16] = { 0x0000U, 0x0000U, 0x11F0U, 0x1110U, 0x7D10U, 0x1110U, 0x1110U, 0x3910U, 0x3510U, 0x5110U, 0x5112U, 0x1212U, 0x1212U, 0x141CU, 0x0000U, 0x0000U };
static const uint16_t glyph_5DF2[16] = { 0x0000U, 0x0000U, 0x1FF8U, 0x0008U, 0x0008U, 0x1008U, 0x1008U, 0x1FF8U, 0x1008U, 0x1000U, 0x1002U, 0x1002U, 0x1006U, 0x0FFCU, 0x0000U, 0x0000U };
static const uint16_t glyph_505C[16] = { 0x0000U, 0x0000U, 0x0860U, 0x0FFEU, 0x1000U, 0x13F8U, 0x3208U, 0x73F8U, 0x5000U, 0x17FEU, 0x1402U, 0x13FCU, 0x1020U, 0x11E0U, 0x0000U, 0x0000U };
static const uint16_t glyph_6B62[16] = { 0x0000U, 0x0000U, 0x0080U, 0x0080U, 0x0880U, 0x0880U, 0x08F8U, 0x0880U, 0x0880U, 0x0880U, 0x0880U, 0x0880U, 0x0880U, 0x3FFCU, 0x0000U, 0x0000U };
static const uint16_t glyph_8FD4[16] = { 0x0000U, 0x0000U, 0x201CU, 0x13E0U, 0x0A00U, 0x0200U, 0x03FCU, 0x7384U, 0x12F8U, 0x1630U, 0x14CCU, 0x1B06U, 0x2800U, 0x47FEU, 0x0000U, 0x0000U };
static const uint16_t glyph_56DE[16] = { 0x0000U, 0x0000U, 0x3FFCU, 0x2004U, 0x2004U, 0x27E4U, 0x2424U, 0x2424U, 0x2424U, 0x2424U, 0x27E4U, 0x2424U, 0x2004U, 0x3FFCU, 0x2004U, 0x0000U };
static const uint16_t glyph_65E0[16] = { 0x0000U, 0x0000U, 0x3FFCU, 0x0100U, 0x0100U, 0x0200U, 0x7FFEU, 0x0200U, 0x0680U, 0x0480U, 0x0C82U, 0x1882U, 0x3082U, 0x60FCU, 0x0000U, 0x0000U };
static const uint16_t glyph_906E[16] = { 0x0000U, 0x0000U, 0x2060U, 0x37FCU, 0x1490U, 0x07FCU, 0x7490U, 0x14F0U, 0x1490U, 0x1400U, 0x1968U, 0x1A54U, 0x2800U, 0x47FCU, 0x0000U, 0x0000U };
static const uint16_t glyph_6321[16] = { 0x0000U, 0x0000U, 0x1040U, 0x1444U, 0x1248U, 0x7950U, 0x13FCU, 0x1004U, 0x1804U, 0x73FCU, 0x1004U, 0x1004U, 0x17FCU, 0x7004U, 0x0000U, 0x0000U };
static const uint16_t glyph_88AB[16] = { 0x0000U, 0x0000U, 0x1020U, 0x0820U, 0x09FCU, 0x3D2CU, 0x0920U, 0x17F8U, 0x1988U, 0x3790U, 0x1150U, 0x1260U, 0x12F0U, 0x158CU, 0x0000U, 0x0000U };
static const uint16_t glyph_95F4[16] = { 0x0000U, 0x0000U, 0x13FCU, 0x0804U, 0x2004U, 0x27E4U, 0x2424U, 0x27E4U, 0x2424U, 0x2424U, 0x27E4U, 0x2404U, 0x2004U, 0x203CU, 0x0000U, 0x0000U };
static const uint16_t glyph_8FC7[16] = { 0x0000U, 0x0000U, 0x2010U, 0x1010U, 0x0BFEU, 0x0010U, 0x3210U, 0x1110U, 0x1110U, 0x1090U, 0x1010U, 0x10F0U, 0x2800U, 0x47FEU, 0x0000U, 0x0000U };
static const uint16_t glyph_7EE7[16] = { 0x0000U, 0x0000U, 0x1020U, 0x22A4U, 0x2A68U, 0x5270U, 0x7220U, 0x22FCU, 0x2260U, 0x7AB8U, 0x02A4U, 0x0320U, 0x1A00U, 0x63FCU, 0x0000U, 0x0000U };
static const uint16_t glyph_7EED[16] = { 0x0000U, 0x0000U, 0x0820U, 0x11FCU, 0x1420U, 0x2BFEU, 0x3882U, 0x1064U, 0x1320U, 0x3CA0U, 0x03FEU, 0x0C70U, 0x30CCU, 0x0302U, 0x0000U, 0x0000U };
static const uint16_t glyph_4E00[16] = { 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x7FFEU, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U };
static const uint16_t glyph_7EA7[16] = { 0x0000U, 0x0800U, 0x13F8U, 0x2108U, 0x4D18U, 0x7910U, 0x219CU, 0x3D84U, 0x6148U, 0x0168U, 0x1F30U, 0x6230U, 0x06CCU, 0x0586U, 0x0000U, 0x0000U };
static const uint16_t glyph_53C2[16] = { 0x0000U, 0x0000U, 0x0340U, 0x0430U, 0x1FF8U, 0x0304U, 0x7FFEU, 0x04E0U, 0x1B58U, 0x7CE6U, 0x0798U, 0x1C70U, 0x0380U, 0x1C00U, 0x0000U, 0x0000U };
static const uint16_t glyph_8BBE[16] = { 0x0000U, 0x0000U, 0x31F8U, 0x1908U, 0x0108U, 0x0208U, 0x760EU, 0x1000U, 0x13F8U, 0x1208U, 0x1530U, 0x18E0U, 0x33B0U, 0x0E0EU, 0x0000U, 0x0000U };
static const uint16_t glyph_7F6E[16] = { 0x0000U, 0x0000U, 0x3FFCU, 0x2244U, 0x3FFCU, 0x0100U, 0x7FFEU, 0x0100U, 0x1FF8U, 0x1008U, 0x1FF8U, 0x1008U, 0x1008U, 0x7FFEU, 0x0000U, 0x0000U };
static const uint16_t glyph_4E0A[16] = { 0x0000U, 0x0000U, 0x0100U, 0x0100U, 0x0100U, 0x0100U, 0x01FCU, 0x0100U, 0x0100U, 0x0100U, 0x0100U, 0x0100U, 0x0100U, 0x7FFEU, 0x0000U, 0x0000U };
static const uint16_t glyph_5347[16] = { 0x0000U, 0x0000U, 0x03A0U, 0x7C20U, 0x0420U, 0x0420U, 0x0420U, 0x7FFCU, 0x0420U, 0x0420U, 0x0420U, 0x0820U, 0x1820U, 0x3020U, 0x0000U, 0x0000U };
static const uint16_t glyph_6C14[16] = { 0x0000U, 0x0000U, 0x0800U, 0x1FFCU, 0x1000U, 0x2FF8U, 0x6000U, 0x7FF0U, 0x0010U, 0x0010U, 0x0012U, 0x0012U, 0x000AU, 0x000CU, 0x0000U, 0x0000U };
static const uint16_t glyph_9600[16] = { 0x0000U, 0x0000U, 0x13FCU, 0x0804U, 0x22E4U, 0x24B4U, 0x24F4U, 0x2F84U, 0x3494U, 0x24E4U, 0x24D4U, 0x2764U, 0x2404U, 0x201CU, 0x0000U, 0x0000U };
static const uint16_t glyph_5F0F[16] = { 0x0000U, 0x0000U, 0x0058U, 0x0048U, 0x7FFEU, 0x0040U, 0x0040U, 0x3F40U, 0x0840U, 0x0820U, 0x0822U, 0x0832U, 0x0F9EU, 0x700CU, 0x0000U, 0x0000U };
static const uint16_t glyph_8BA1[16] = { 0x0000U, 0x0000U, 0x2020U, 0x1020U, 0x0820U, 0x0020U, 0x73FEU, 0x1020U, 0x1020U, 0x1020U, 0x1020U, 0x1220U, 0x1C20U, 0x1820U, 0x0000U, 0x0000U };
static const uint16_t glyph_63A7[16] = { 0x0000U, 0x0000U, 0x1040U, 0x1020U, 0x13FCU, 0x7A04U, 0x1098U, 0x130CU, 0x1E02U, 0x73FCU, 0x1040U, 0x1040U, 0x1040U, 0x77FCU, 0x0000U, 0x0000U };
static const uint16_t glyph_5236[16] = { 0x0000U, 0x0000U, 0x1404U, 0x3424U, 0x3FA4U, 0x6424U, 0x4424U, 0x7FE4U, 0x0424U, 0x3FA4U, 0x24A4U, 0x2484U, 0x2784U, 0x043CU, 0x0000U, 0x0000U };

static const cjk_glyph_t cjk_glyphs[] = {
    {0x6253U, glyph_6253},
    {0x5B54U, glyph_5B54},
    {0x83DCU, glyph_83DC},
    {0x5355U, glyph_5355},
    {0x6570U, glyph_6570},
    {0x4E0BU, glyph_4E0B},
    {0x538BU, glyph_538B},
    {0x77EDU, glyph_77ED},
    {0x6309U, glyph_6309},
    {0x52A0U, glyph_52A0},
    {0x53CCU, glyph_53CC},
    {0x51FBU, glyph_51FB},
    {0x51CFU, glyph_51CF},
    {0x957FU, glyph_957F},
    {0x5207U, glyph_5207},
    {0x6362U, glyph_6362},
    {0x8D85U, glyph_8D85},
    {0x542FU, glyph_542F},
    {0x52A8U, glyph_52A8},
    {0x8FD0U, glyph_8FD0},
    {0x884CU, glyph_884C},
    {0x7B2CU, glyph_7B2C},
    {0x7B49U, glyph_7B49},
    {0x5F85U, glyph_5F85},
    {0x79BBU, glyph_79BB},
    {0x5F00U, glyph_5F00},
    {0x5BFBU, glyph_5BFB},
    {0x627EU, glyph_627E},
    {0x5B9AU, glyph_5B9A},
    {0x4F4DU, glyph_4F4D},
    {0x7535U, glyph_7535},
    {0x94BBU, glyph_94BB},
    {0x5B8CU, glyph_5B8C},
    {0x6210U, glyph_6210},
    {0x65B9U, glyph_65B9},
    {0x5411U, glyph_5411},
    {0x53CDU, glyph_53CD},
    {0x8F6CU, glyph_8F6C},
    {0x6545U, glyph_6545},
    {0x969CU, glyph_969C},
    {0x65F6U, glyph_65F6},
    {0x6BEBU, glyph_6BEB},
    {0x79D2U, glyph_79D2},
    {0x91CAU, glyph_91CA},
    {0x653EU, glyph_653E},
    {0x4F20U, glyph_4F20},
    {0x611FU, glyph_611F},
    {0x5668U, glyph_5668},
    {0x673AU, glyph_673A},
    {0x5DF2U, glyph_5DF2},
    {0x505CU, glyph_505C},
    {0x6B62U, glyph_6B62},
    {0x8FD4U, glyph_8FD4},
    {0x56DEU, glyph_56DE},
    {0x65E0U, glyph_65E0},
    {0x906EU, glyph_906E},
    {0x6321U, glyph_6321},
    {0x88ABU, glyph_88AB},
    {0x95F4U, glyph_95F4},
    {0x8FC7U, glyph_8FC7},
    {0x7EE7U, glyph_7EE7},
    {0x7EEDU, glyph_7EED},
    {0x4E00U, glyph_4E00},
    {0x7EA7U, glyph_7EA7},
    {0x53C2U, glyph_53C2},
    {0x8BBEU, glyph_8BBE},
    {0x7F6EU, glyph_7F6E},
    {0x4E0AU, glyph_4E0A},
    {0x5347U, glyph_5347},
    {0x6C14U, glyph_6C14},
    {0x9600U, glyph_9600},
    {0x5F0FU, glyph_5F0F},
    {0x8BA1U, glyph_8BA1},
    {0x63A7U, glyph_63A7},
    {0x5236U, glyph_5236}
};

static void lcd_delay_ms(uint32_t delay)
{
    const uint32_t started = g_millis;

    while ((uint32_t)(g_millis - started) < delay) {
    }
}

static void lcd_transfer_begin(bool data)
{
    gpiob_write(g_lcd_config.cs_pin, false);
    gpiob_write(g_lcd_config.dc_pin, data);
}

static void lcd_transfer_byte(uint8_t value)
{
    uint32_t bit;

    for (bit = 0U; bit < 8U; ++bit) {
        gpiob_write(g_lcd_config.scl_pin, false);
        gpiob_write(g_lcd_config.sda_pin, (value & 0x80U) != 0U);
        gpiob_write(g_lcd_config.scl_pin, true);
        value <<= 1U;
    }
}

static void lcd_transfer_end(void)
{
    gpiob_write(g_lcd_config.cs_pin, true);
}

static void lcd_command(uint8_t command)
{
    lcd_transfer_begin(false);
    lcd_transfer_byte(command);
    lcd_transfer_end();
}

static void lcd_data8(uint8_t data)
{
    lcd_transfer_begin(true);
    lcd_transfer_byte(data);
    lcd_transfer_end();
}

static void lcd_data16(uint16_t data)
{
    lcd_data8((uint8_t)(data >> 8U));
    lcd_data8((uint8_t)data);
}

static void lcd_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
    lcd_command(0x2AU);
    lcd_data16(x1);
    lcd_data16(x2);
    lcd_command(0x2BU);
    lcd_data16((uint16_t)(y1 + LCD_ROW_OFFSET));
    lcd_data16((uint16_t)(y2 + LCD_ROW_OFFSET));
    lcd_command(0x2CU);
}

static void lcd_fill(uint16_t x, uint16_t y, uint16_t width, uint16_t height,
                     uint16_t color)
{
    uint32_t pixels;

    if ((width == 0U) || (height == 0U)) {
        return;
    }

    lcd_set_window(x, y, (uint16_t)(x + width - 1U),
                   (uint16_t)(y + height - 1U));
    lcd_transfer_begin(true);
    pixels = (uint32_t)width * height;
    while (pixels > 0U) {
        lcd_transfer_byte((uint8_t)(color >> 8U));
        lcd_transfer_byte((uint8_t)color);
        --pixels;
    }
    lcd_transfer_end();
}

static const uint8_t *lcd_glyph(char character)
{
    static const uint8_t glyphs[36][7] = {
        {14U,17U,19U,21U,25U,17U,14U},
        {4U,12U,4U,4U,4U,4U,14U},
        {14U,17U,1U,2U,4U,8U,31U},
        {30U,1U,1U,14U,1U,1U,30U},
        {2U,6U,10U,18U,31U,2U,2U},
        {31U,16U,30U,1U,1U,17U,14U},
        {6U,8U,16U,30U,17U,17U,14U},
        {31U,1U,2U,4U,8U,8U,8U},
        {14U,17U,17U,14U,17U,17U,14U},
        {14U,17U,17U,15U,1U,2U,12U},
        {14U,17U,17U,31U,17U,17U,17U},
        {30U,17U,17U,30U,17U,17U,30U},
        {14U,17U,16U,16U,16U,17U,14U},
        {30U,17U,17U,17U,17U,17U,30U},
        {31U,16U,16U,30U,16U,16U,31U},
        {31U,16U,16U,30U,16U,16U,16U},
        {14U,17U,16U,23U,17U,17U,15U},
        {17U,17U,17U,31U,17U,17U,17U},
        {14U,4U,4U,4U,4U,4U,14U},
        {1U,1U,1U,1U,17U,17U,14U},
        {17U,18U,20U,24U,20U,18U,17U},
        {16U,16U,16U,16U,16U,16U,31U},
        {17U,27U,21U,21U,17U,17U,17U},
        {17U,25U,21U,19U,17U,17U,17U},
        {14U,17U,17U,17U,17U,17U,14U},
        {30U,17U,17U,30U,16U,16U,16U},
        {14U,17U,17U,17U,21U,18U,13U},
        {30U,17U,17U,30U,20U,18U,17U},
        {15U,16U,16U,14U,1U,1U,30U},
        {31U,4U,4U,4U,4U,4U,4U},
        {17U,17U,17U,17U,17U,17U,14U},
        {17U,17U,17U,17U,17U,10U,4U},
        {17U,17U,17U,21U,21U,21U,10U},
        {17U,17U,10U,4U,10U,17U,17U},
        {17U,17U,10U,4U,4U,4U,4U},
        {31U,1U,2U,4U,8U,16U,31U}
    };
    static const uint8_t blank[7] = {0U,0U,0U,0U,0U,0U,0U};
    static const uint8_t plus[7] = {0U,4U,4U,31U,4U,4U,0U};
    static const uint8_t minus[7] = {0U,0U,0U,31U,0U,0U,0U};
    static const uint8_t slash[7] = {1U,2U,4U,8U,16U,0U,0U};
    static const uint8_t colon[7] = {0U,4U,0U,0U,4U,0U,0U};
    static const uint8_t dot[7] = {0U,0U,0U,0U,0U,12U,12U};
    static const uint8_t star[7] = {0U,21U,14U,31U,14U,21U,0U};
    static const uint8_t greater[7] = {16U,8U,4U,2U,4U,8U,16U};

    if ((character >= '0') && (character <= '9')) {
        return glyphs[(uint32_t)(character - '0')];
    }
    if ((character >= 'A') && (character <= 'Z')) {
        return glyphs[10U + (uint32_t)(character - 'A')];
    }

    switch (character) {
    case '+': return plus;
    case '-': return minus;
    case '/': return slash;
    case ':': return colon;
    case '.': return dot;
    case '*': return star;
    case '>': return greater;
    default: return blank;
    }
}

static void lcd_draw_char(uint16_t x, uint16_t y, char character,
                          uint16_t foreground)
{
    const uint8_t *rows;
    uint32_t row;
    uint32_t column;

    if ((character >= 'a') && (character <= 'z')) {
        character = (char)(character - ('a' - 'A'));
    }
    rows = lcd_glyph(character);
    lcd_set_window(x, y, (uint16_t)(x + 5U), (uint16_t)(y + 7U));
    lcd_transfer_begin(true);
    for (row = 0U; row < 8U; ++row) {
        for (column = 0U; column < 6U; ++column) {
            uint16_t color = COLOR_BACKGROUND;

            if ((row < 7U) && (column < 5U) &&
                ((rows[row] & (1U << (4U - column))) != 0U)) {
                color = foreground;
            }
            lcd_transfer_byte((uint8_t)(color >> 8U));
            lcd_transfer_byte((uint8_t)color);
        }
    }
    lcd_transfer_end();
}

static const uint16_t *lcd_cjk_glyph(uint16_t code)
{
    uint32_t index;

    for (index = 0U; index < (uint32_t)(sizeof(cjk_glyphs) /
                                         sizeof(cjk_glyphs[0])); ++index) {
        if (cjk_glyphs[index].code == code) {
            return cjk_glyphs[index].rows;
        }
    }
    return 0;
}

static void lcd_draw_cjk(uint16_t x, uint16_t y, uint16_t code,
                         uint16_t foreground)
{
    const uint16_t *rows = lcd_cjk_glyph(code);
    uint32_t row;
    uint32_t column;

    if (rows == 0) {
        return;
    }

    lcd_set_window(x, y, (uint16_t)(x + 15U), (uint16_t)(y + 15U));
    lcd_transfer_begin(true);
    for (row = 0U; row < 16U; ++row) {
        for (column = 0U; column < 16U; ++column) {
            const uint16_t color = (rows[row] & (1U << (15U - column))) != 0U ?
                                   foreground : COLOR_BACKGROUND;
            lcd_transfer_byte((uint8_t)(color >> 8U));
            lcd_transfer_byte((uint8_t)color);
        }
    }
    lcd_transfer_end();
}

static uint16_t lcd_draw_cjk_text(uint16_t x, uint16_t y,
                                  const uint16_t *text, uint32_t count,
                                  uint16_t color)
{
    uint32_t index;

    for (index = 0U; index < count; ++index) {
        lcd_draw_cjk(x, y, text[index], color);
        x = (uint16_t)(x + 16U);
    }
    return x;
}

static uint16_t lcd_draw_ascii_text(uint16_t x, uint16_t y, const char *text,
                                    uint16_t color)
{
    while (*text != '\0') {
        lcd_draw_char(x, y, *text, color);
        x = (uint16_t)(x + 6U);
        ++text;
    }
    return x;
}

static uint16_t lcd_draw_u32(uint16_t x, uint16_t y, uint32_t value,
                             uint32_t minimum_digits, uint16_t color)
{
    char digits[10];
    uint32_t count = 0U;

    do {
        digits[count] = (char)('0' + (value % 10U));
        value /= 10U;
        ++count;
    } while ((value != 0U) && (count < (uint32_t)sizeof(digits)));

    while (count < minimum_digits) {
        digits[count] = '0';
        ++count;
    }

    while (count > 0U) {
        --count;
        lcd_draw_char(x, y, digits[count], color);
        x = (uint16_t)(x + 6U);
    }
    return x;
}

static uint16_t lcd_draw_seconds(uint16_t x, uint16_t y,
                                 uint32_t milliseconds, uint16_t color)
{
    const char fraction = ((milliseconds % 1000U) >= 500U) ? '5' : '0';

    x = lcd_draw_u32(x, y, milliseconds / 1000U, 2U, color);
    x = lcd_draw_ascii_text(x, y, ".", color);
    lcd_draw_char(x, y, fraction, color);
    return (uint16_t)(x + 6U);
}


// show the words of the pages
static const uint16_t text_level_one_menu[] =
    {0x4E00U,0x7EA7U,0x83DCU,0x5355U};
static const uint16_t text_run[] = {0x8FD0U,0x884CU};
static const uint16_t text_settings[] = {0x8BBEU,0x7F6EU};
static const uint16_t text_return[] = {0x8FD4U,0x56DEU};
static const uint16_t text_parameter_settings[] =
    {0x53C2U,0x6570U,0x8BBEU,0x7F6EU};
static const uint16_t text_down_time[] =
    {0x4E0BU,0x538BU,0x65F6U,0x95F4U};
static const uint16_t text_up_time[] =
    {0x4E0AU,0x5347U,0x65F6U,0x95F4U};
static const uint16_t text_holes[] OLED_UNUSED = {0x6700U,0x5927U,0x5B54U,0x6570U};
static const uint16_t text_valve_method[] =
    {0x6C14U,0x9600U,0x65B9U,0x5F0FU};
static const uint16_t text_timed_control[] =
    {0x8BA1U,0x65F6U,0x63A7U,0x5236U};
static const uint16_t text_sensor_control[] =
    {0x4F20U,0x611FU,0x5668U,0x63A7U,0x5236U};
static const uint16_t text_seconds[] = {0x79D2U};
static const uint16_t text_running[] = {0x6253U,0x5B54U,0x8FD0U,0x884CU};
static const uint16_t text_number[] OLED_UNUSED = {0x7B2CU};
static const uint16_t text_search_hole[] =
    {0x5BFBU,0x627EU,0x5B9AU,0x4F4DU,0x5B54U};
static const uint16_t text_drilling[] = {0x6C14U,0x9600U,0x4E0BU,0x538BU};
static const uint16_t text_raising[] = {0x6C14U,0x9600U,0x4E0AU,0x5347U};
// static const uint16_t text_wait_clear[] = {0x7B49U, 0x5F85U, 0x79BBU, 0x5F00U}; //等待离开
static const uint16_t text_complete[] = {0x6253U,0x5B54U,0x5B8CU,0x6210U};
static const uint16_t text_direction_reverse[] OLED_UNUSED =
    {0x65B9U,0x5411U,0x53CDU,0x8F6CU};

/* 新增：自检和错误相关文字 */
static const uint16_t text_self_test[] OLED_UNUSED = {0x81EAU, 0x6D4BU, 0x6D4BU};   // 自检
static const uint16_t text_detected[] OLED_UNUSED = {0x68C0U, 0x6D4BU, 0x5230U};   // 检测到
static const uint16_t text_error[] OLED_UNUSED = {0x9519U, 0x8BEFU};               // 错误
static const uint16_t text_mismatch[] OLED_UNUSED = {0x4E0DU, 0x5339U, 0x914DU};   // 不匹配
static const uint16_t text_max_holes[] OLED_UNUSED = {0x6700U, 0x5927U, 0x5B54U, 0x6570U}; // 最大孔数
static const uint16_t text_punch_count[] OLED_UNUSED = {0x4E0BU, 0x538BU, 0x6B21U, 0x6570U}; // 下压次数

static void lcd_send_init_sequence(void)
{
    static const uint8_t gamma_positive[16] =
        {0x0BU,0x17U,0x0AU,0x0DU,0x1AU,0x19U,0x16U,0x1DU,
         0x21U,0x26U,0x37U,0x3CU,0x00U,0x09U,0x05U,0x10U};
    static const uint8_t gamma_negative[16] =
        {0x0CU,0x19U,0x09U,0x0DU,0x1BU,0x19U,0x15U,0x1DU,
         0x21U,0x26U,0x39U,0x3EU,0x00U,0x09U,0x05U,0x10U};
    uint32_t index;

    lcd_command(0x11U);
    lcd_delay_ms(120U);
    lcd_command(0xB1U); lcd_data8(0x05U); lcd_data8(0x3CU); lcd_data8(0x3CU);
    lcd_command(0xB2U); lcd_data8(0x05U); lcd_data8(0x3CU); lcd_data8(0x3CU);
    lcd_command(0xB3U); lcd_data8(0x05U); lcd_data8(0x3CU); lcd_data8(0x3CU);
    lcd_data8(0x05U); lcd_data8(0x3CU); lcd_data8(0x3CU);
    lcd_command(0xB4U); lcd_data8(0x03U);
    lcd_command(0xC0U); lcd_data8(0x0EU); lcd_data8(0x0EU); lcd_data8(0x04U);
    lcd_command(0xC1U); lcd_data8(0xC5U);
    lcd_command(0xC2U); lcd_data8(0x0DU); lcd_data8(0x00U);
    lcd_command(0xC3U); lcd_data8(0x8DU); lcd_data8(0x2AU);
    lcd_command(0xC4U); lcd_data8(0x8DU); lcd_data8(0xEEU);
    lcd_command(0xC5U); lcd_data8(0x06U);
    lcd_command(0x36U); lcd_data8(0x78U);
    lcd_command(0x3AU); lcd_data8(0x55U);
    lcd_command(0xE0U);
    for (index = 0U; index < 16U; ++index) { lcd_data8(gamma_positive[index]); }
    lcd_command(0xE1U);
    for (index = 0U; index < 16U; ++index) { lcd_data8(gamma_negative[index]); }
    lcd_command(0x29U);
}

void oled_init(const oled_config_t *config)
{
    g_lcd_config = *config;

    RCC_APB2ENR |= RCC_AFIOEN | RCC_IOPBEN;
    AFIO_MAPR = (AFIO_MAPR & ~(0x7UL << 24U)) | (0x2UL << 24U);

    gpiob_write(g_lcd_config.cs_pin, true);
    gpiob_write(g_lcd_config.res_pin, true);
    gpiob_write(g_lcd_config.sda_pin, false);
    gpiob_write(g_lcd_config.dc_pin, false);
    gpiob_write(g_lcd_config.scl_pin, false);
    gpiob_config_pin(g_lcd_config.cs_pin, GPIO_OUTPUT_PP_2MHZ);
    gpiob_config_pin(g_lcd_config.res_pin, GPIO_OUTPUT_PP_2MHZ);
    gpiob_config_pin(g_lcd_config.sda_pin, GPIO_OUTPUT_PP_2MHZ);
    gpiob_config_pin(g_lcd_config.dc_pin, GPIO_OUTPUT_PP_2MHZ);
    gpiob_config_pin(g_lcd_config.scl_pin, GPIO_OUTPUT_PP_2MHZ);

    gpiob_write(g_lcd_config.res_pin, false);
    lcd_delay_ms(100U);
    gpiob_write(g_lcd_config.res_pin, true);
    lcd_delay_ms(100U);
    lcd_send_init_sequence();
    lcd_fill(0U, 0U, LCD_WIDTH, LCD_HEIGHT, COLOR_BACKGROUND);
}

static uint16_t lcd_draw_key_action(uint16_t y, const char *key,
                                    const uint16_t *action,
                                    uint32_t action_length)
{
    uint16_t x = lcd_draw_ascii_text(2U, y, key, COLOR_SELECTED);

    x = (uint16_t)(x + 6U);
    return lcd_draw_cjk_text(x, y, action, action_length, COLOR_TEXT);
}

static uint16_t lcd_draw_setting_prefix(uint16_t y, bool selected)
{
    lcd_draw_char(2U, y, selected ? '>' : ' ',
                  selected ? COLOR_SELECTED : COLOR_TEXT);
    return 12U;
}

void oled_show_main_menu(void)
{
    lcd_fill(0U, 0U, LCD_WIDTH, LCD_HEIGHT, COLOR_BACKGROUND);
    (void)lcd_draw_cjk_text(2U, 0U, text_level_one_menu, 4U,
                             COLOR_SUCCESS);
    (void)lcd_draw_key_action(16U, "KEYA", text_run, 2U);
    (void)lcd_draw_key_action(32U, "KEYB", text_settings, 2U);
    (void)lcd_draw_key_action(48U, "KEYC", text_return, 2U);
}

/* 修改：增加下压次数参数，显示4个设置项：下压时间、上升时间、最大孔数、下压次数 */
void oled_show_settings(uint32_t punch_time_ms, uint32_t raise_time_ms,
                        uint32_t max_hole_count, uint32_t punch_count,
                        bool sensor_mode, uint32_t selection)
{
    uint16_t color;
    uint16_t x;

    lcd_fill(0U, 0U, LCD_WIDTH, LCD_HEIGHT, COLOR_BACKGROUND);

    if (selection < 4U) {
        (void)lcd_draw_cjk_text(2U, 0U, text_parameter_settings, 4U,
                                 COLOR_SUCCESS);

        /* 第0项：下压时间 */
        color = (selection == 0U) ? COLOR_SELECTED : COLOR_TEXT;
        x = lcd_draw_setting_prefix(16U, selection == 0U);
        x = lcd_draw_cjk_text(x, 16U, text_down_time, 4U, color);
        x = lcd_draw_ascii_text(x, 16U, ":", color);
        x = lcd_draw_seconds(x, 16U, punch_time_ms, color);
        (void)lcd_draw_cjk_text(x, 16U, text_seconds, 1U, color);

        /* 第1项：上升时间 */
        color = (selection == 1U) ? COLOR_SELECTED : COLOR_TEXT;
        x = lcd_draw_setting_prefix(32U, selection == 1U);
        x = lcd_draw_cjk_text(x, 32U, text_up_time, 4U, color);
        x = lcd_draw_ascii_text(x, 32U, ":", color);
        x = lcd_draw_seconds(x, 32U, raise_time_ms, color);
        (void)lcd_draw_cjk_text(x, 32U, text_seconds, 1U, color);

        /* 第2项：最大孔数。字库没有“最大”，这里用 ASCII 保证显示完整。 */
        color = (selection == 2U) ? COLOR_SELECTED : COLOR_TEXT;
        x = lcd_draw_setting_prefix(48U, selection == 2U);
        x = lcd_draw_ascii_text(x, 48U, "MAX:", color);
        (void)lcd_draw_u32(x, 48U, max_hole_count, 3U, color);

        /* 第3项：下压次数。字库没有“次”，这里用 ASCII 保证显示完整。 */
        color = (selection == 3U) ? COLOR_SELECTED : COLOR_TEXT;
        x = lcd_draw_setting_prefix(64U, selection == 3U);
        x = lcd_draw_ascii_text(x, 64U, "PUNCH:", color);
        (void)lcd_draw_u32(x, 64U, punch_count, 3U, color);
    } else {
        /* 气阀控制模式选择：4=定时控制，5=传感器控制 */
        (void)lcd_draw_cjk_text(2U, 0U, text_valve_method, 4U,
                                 COLOR_SUCCESS);

        /* 传感器控制（第5项） */
        color = (selection == 5U) ? COLOR_SELECTED : COLOR_TEXT;
        x = lcd_draw_setting_prefix(16U, selection == 5U);
        x = lcd_draw_cjk_text(x, 16U, text_sensor_control, 5U, color);

        /* 定时控制（第4项） */
        color = (selection == 4U) ? COLOR_SELECTED : COLOR_TEXT;
        x = lcd_draw_setting_prefix(32U, selection == 4U);
        x = lcd_draw_cjk_text(x, 32U, text_timed_control, 4U, color);

        (void)lcd_draw_key_action(64U, "KEYC", text_return, 2U);
    }
}

void oled_show_running(uint32_t holes_punched, uint32_t hole_count,
                      oled_activity_t activity, bool sensor_mode,
                      bool sensor_active,
                       bool down_limit_active, bool up_limit_active)
{
    uint32_t displayed_hole;
    uint16_t x;

    if (activity == OLED_ACTIVITY_SEARCHING) {
        /* 寻找孔：显示下一个孔 */
        displayed_hole = (holes_punched < hole_count) ?
                        holes_punched + 1U : hole_count;
    } else if (holes_punched == 0U) {
        /* 第一次下压：显示第一个孔 */
        displayed_hole = 1U;
    } else {
        /* 下压页面：显示当前孔 */
        displayed_hole = (holes_punched <= hole_count) ?
                        holes_punched : hole_count;
    }

    lcd_fill(0U, 0U, LCD_WIDTH, LCD_HEIGHT, COLOR_BACKGROUND);
    (void)lcd_draw_cjk_text(2U, 0U, text_running, 4U, COLOR_SUCCESS);
    x = lcd_draw_ascii_text(2U, 16U, "HOLE:", COLOR_TEXT);
    x = lcd_draw_u32(x, 16U, displayed_hole, 3U, COLOR_TEXT);
    x = lcd_draw_ascii_text(x, 16U, "/", COLOR_TEXT);
    (void)lcd_draw_u32(x, 16U, hole_count, 3U, COLOR_TEXT);

    if (activity == OLED_ACTIVITY_DRILLING) {
        (void)lcd_draw_cjk_text(2U, 32U, text_drilling, 4U, COLOR_WARNING);
    } else if (activity == OLED_ACTIVITY_RAISING) {
        (void)lcd_draw_cjk_text(2U, 32U, text_raising, 4U, COLOR_SELECTED);
    } else if (activity == OLED_ACTIVITY_STARTING) {
        (void)lcd_draw_ascii_text(2U, 32U, "START", COLOR_SUCCESS);
    } else {
        (void)lcd_draw_cjk_text(2U, 32U, text_search_hole, 5U,
                                 COLOR_SELECTED);
    }

    (void)lcd_draw_key_action(48U, "KEYC", text_return, 2U);
    x = lcd_draw_ascii_text(2U, 64U, "P:", COLOR_TEXT);
    lcd_draw_char(x, 64U, sensor_active ? '1' : '0', COLOR_TEXT);
    x = lcd_draw_ascii_text((uint16_t)(x + 12U), 64U, "D:", COLOR_TEXT);
    lcd_draw_char(x, 64U, down_limit_active ? '1' : '0', COLOR_TEXT);
    x = lcd_draw_ascii_text((uint16_t)(x + 12U), 64U, "U:", COLOR_TEXT);
    lcd_draw_char(x, 64U, up_limit_active ? '1' : '0', COLOR_TEXT);
    x = lcd_draw_ascii_text(74U, 64U, "M:", COLOR_TEXT);
    lcd_draw_char(x, 64U, sensor_mode ? 'S' : 'T', COLOR_TEXT);
}

void oled_show_complete(uint32_t hole_count)
{
    uint16_t x;

    lcd_fill(0U, 0U, LCD_WIDTH, LCD_HEIGHT, COLOR_BACKGROUND);
    (void)lcd_draw_cjk_text(2U, 0U, text_complete, 4U, COLOR_SUCCESS);
    x = lcd_draw_ascii_text(2U, 16U, "MAX:", COLOR_TEXT);
    (void)lcd_draw_u32(x, 16U, hole_count, 3U, COLOR_TEXT);
    (void)lcd_draw_cjk_text(2U, 32U, text_return, 2U,
                             COLOR_SELECTED);
    (void)lcd_draw_key_action(48U, "KEYC", text_return, 2U);
}

/* 新增：自检状态显示 */
void oled_show_self_test(uint32_t max_hole_count, uint32_t detected_holes,
                         const char *status)
{
    uint16_t x;

    lcd_fill(0U, 0U, LCD_WIDTH, LCD_HEIGHT, COLOR_BACKGROUND);
    (void)lcd_draw_ascii_text(2U, 0U, "SELF TEST", COLOR_WARNING);
    (void)lcd_draw_ascii_text(2U, 16U, status, COLOR_TEXT);

    x = lcd_draw_ascii_text(2U, 32U, "MAX:", COLOR_TEXT);
    (void)lcd_draw_u32(x, 32U, max_hole_count, 3U, COLOR_TEXT);

    x = lcd_draw_ascii_text(2U, 48U, "GET:", COLOR_TEXT);
    (void)lcd_draw_u32(x, 48U, detected_holes, 3U, COLOR_TEXT);

    (void)lcd_draw_key_action(64U, "KEYC", text_return, 2U);
}

/* 新增：自检错误显示 */
void oled_show_self_test_error(uint32_t max_hole_count, uint32_t detected_holes)
{
    uint16_t x;

    lcd_fill(0U, 0U, LCD_WIDTH, LCD_HEIGHT, COLOR_BACKGROUND);
    (void)lcd_draw_ascii_text(2U, 0U, "SELF TEST", COLOR_WARNING);
    (void)lcd_draw_ascii_text(2U, 16U, "COUNT ERR", COLOR_WARNING);
    (void)lcd_draw_ascii_text(2U, 32U, "NOT MATCH", COLOR_WARNING);

    x = lcd_draw_ascii_text(2U, 48U, "MAX:", COLOR_TEXT);
    x = lcd_draw_u32(x, 48U, max_hole_count, 3U, COLOR_TEXT);
    x = lcd_draw_ascii_text((uint16_t)(x + 12U), 48U, "GET:", COLOR_TEXT);
    (void)lcd_draw_u32(x, 48U, detected_holes, 3U, COLOR_TEXT);

    (void)lcd_draw_key_action(64U, "KEYC", text_return, 2U);
}
