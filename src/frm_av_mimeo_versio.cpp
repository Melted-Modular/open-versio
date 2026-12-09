#include "hardware/versio_brd.h"
#include <mcu/stm/h750/mcu_h750_sram_flash.h>
#include "av_mimeo_versio.h"

int main()
{
    return versio::versio_main<versio::av_mimeo_versio<32>, 96000>();
}
