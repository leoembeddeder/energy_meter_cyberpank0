#ifndef METER_CONFIG_H
#define METER_CONFIG_H

#define METER_DRT301M    1
#define METER_SDM120     2

// Выберите одну модель здесь или задайте METER_MODEL в настройках сборки.
#ifndef METER_MODEL
#define METER_MODEL      METER_DRT301M
#endif

#if METER_MODEL != METER_DRT301M && METER_MODEL != METER_SDM120
#error "Unsupported METER_MODEL: select METER_DRT301M or METER_SDM120"
#endif

#endif
