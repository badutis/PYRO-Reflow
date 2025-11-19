#ifndef THERMISTOR_TABLE_H
#define THERMISTOR_TABLE_H

#include <stdint.h>
#include <stdbool.h>

// NTC Thermistor parametrai
#define THERM_TABLE_SIZE 2647      // Pilnas lookup table dydis
#define THERM_ADC_MIN 85           // Minimali ADC reikšmė (LOWESTTHERM)
#define THERM_ADC_MAX 2731         // Maksimali ADC reikšmė (85 + 2646)
#define THERM_TEMP_MIN 23.0f       // Minimali temperatūra
#define THERM_TEMP_MAX 209.722f    // Maksimali temperatūra
#define THERM_INVALID_TEMP -999.0f // Klaidos indikatorius

/**
 * @brief NTC Thermistor lookup table (kalibravimo duomenys)
 *
 * Šis masyvas yra kalibravimo lentelė, kuri konvertuoja ADC reikšmes
 * į temperatūrą Celsijumi. NTC thermistor turi nelinijinę charakteristiką,
 * todėl būtinas pilnas lookup table be compression.
 *
 * Charakteristikos:
 * - Žemoje temp: Aukštas jautrumas (~0.45°C/ADC)
 * - Vidutinėje temp: Vidutinis jautrumas (~0.1°C/ADC)
 * - Aukštoje temp: Žemas jautrumas (~0.03°C/ADC)
 *
 * @note Šis masyvas užima ~10.6KB Flash atminties
 */
float thermistor_adc_to_temp(uint16_t adc_value);

/**
 * @brief Gauti temperatūrą su linear interpolation (didesnis tikslumas)
 *
 * Kadangi ADC duoda 12-bit reikšmes (0-4095), bet mes turime tik
 * kas ADC reikšmės duomenį, interpoliacija padidina tikslumą.
 *
 * @param adc_value_raw Raw ADC skaitymas (gali būti float dėl averaging)
 * @return float Temperatūra su interpoliacija
 */
float thermistor_adc_to_temp_interpolated(float adc_value_raw);

/**
 * @brief Patikrinti ar thermistor readings yra galiojančiame diapazone
 */
bool thermistor_is_reading_valid(uint16_t adc_value);

/**
 * @brief Gauti apytikslę ADC reikšmę pagal temperatūrą (reverse lookup)
 * Naudojama testavimui / debugging
 */
uint16_t thermistor_temp_to_adc_approx(float temp);

#endif
