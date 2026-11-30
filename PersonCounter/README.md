
# Personräknare med VL53L1X

En dubbelriktad personräknare som använder ESP32 och
avståndssensorn VL53L1X (Time-of-Flight).

## Hårdvara

- ESP32 Dev Module
- VL53L1X ToF-sensor

## Kopplingar

| VL53L1X | ESP32 |
|---------|-------|
| VIN     | 3.3V  |
| GND     | GND   |
| SDA     | GPIO21 |
| SCL     | GPIO22 |

## Mjukvara

- PlatformIO
- ESP-IDF
- C
- FreeRTOS
- STMicroelectronics VL53L1X ULD v3.5.5

## Funktionalitet

Sensorn använder två mätzoner för att avgöra i vilken
riktning en person passerar genom en dörröppning.

- Zon 1 till zon 2: ökar personantalet.
- Zon 2 till zon 1: minskar personantalet.
- Automatisk bakgrundskalibrering vid uppstart.
- Individuell detektionsgräns för varje zon.
- Detektionsgränsen beräknas genom att dra av 150 mm
  från det uppmätta bakgrundsavståndet.
- Om kalibreringen misslyckas används en reservgräns
  på 1500 mm.

Personräknaren körs i en separat FreeRTOS-task för
att underlätta integration med övriga systemet.

## Sensorinställningar

| Parameter | Värde |
|-----------|-------|
| Avståndsläge | Long |
| Mättid | 33 ms |
| Mätintervall | 40 ms |
| ROI-storlek | 8 x 16 |
| Zoncentrum | 175, 231 |
| Kalibreringsmätningar | 20 per zon |
| Kalibreringsmarginal | 150 mm |
| Reservgräns | 1500 mm |
| Hysteres | 20 mm |
| Passage-timeout | 3000 ms |

## Filstruktur

- main.c: startar personräknaren.
- person_counter.c: sensorinitiering, kalibrering
  och personräkningsalgoritm.
- person_counter.h: personräknarens gränssnitt.
- VL53L1X_api.c/.h: ST:s sensordrivrutin.
- vl53l1_platform.c/.h: I2C-kommunikation med ESP-IDF.
- vl53l1_types.h: drivrutinens datatyper.

## Starta projektet

1. Öppna projektet i PlatformIO.
2. Anslut ESP32 och sensorn enligt kopplingstabellen.
3. Kompilera och ladda upp programmet.
4. Öppna Serial Monitor med 115200 baud.
5. Håll mätområdet tomt under kalibreringen.
6. Testa personräkningen i båda riktningarna.

Vid omplacering av sensorn behöver ESP32 startas om
för att kalibrera mot den nya omgivningen.

## Projektstatus

Personräknaren har implementerats och funktionstestats
som en fristående prototyp.

## Licens och tredjepartskod

Projektet använder VL53L1X ULD från STMicroelectronics.
Ursprungliga copyright-kommentarer och den medföljande
licensfilen LICENSE.txt har behållits.

Drivrutin:
https://www.st.com/en/embedded-software/stsw-img009.html
