# Användarguide: mesh-kommunikation för applikationsmoduler

## Målgrupp och gränssnitt

Den här guiden riktar sig till applikationsmoduler som ska skicka eller ta
emot data via ESP-MESH. Modulerna behöver bara inkludera det publika
gränssnittet:

```c
#include "mesh_comm.h"
```

Huvudprogrammet/systemintegrationen äger initiering av transporten och start
av TX/RX-taskerna. Applikationsmoduler ska inte starta egna mesh-tasker eller
skicka direkt med ESP-MESH-API:t.

## Startordning

Huvudprogrammet anropar `mesh_comm_init()` en gång och startar TX/RX-taskerna.
En applikationsmodul ska inte initiera eller starta transporten själv.

Moduler registrerar sina mottagnings-callbacks vid uppstart. Huvudprogrammet
anropar modulernas initiering innan RX-tasken börjar behandla meddelanden:

```c
esp_err_t sensor_module_init(void)
{
    return mesh_comm_register_app_callback(
        APP_MSG_SENSOR_SAMPLE,
        sensor_receive_callback,
        NULL);
}
```

Kontrollera registreringens returvärde. Det kan misslyckas om parametrarna är
ogiltiga eller callback-tabellen är full. Registrera callbacks vid uppstart,
inte inifrån en RX-callback eller medan meddelanden behandlas.

## Applikationens meddelande-ID:n och payload

Applikationstyper använder 16-bitars `mesh_app_message_type_t`-värden. Värdet
0 är reserverat (`MESH_APP_MESSAGE_TYPE_INVALID`). Definiera ID:n i en
gemensam applikationsheader och dela definitionerna mellan berörda moduler och
noder.

Ett sätt att undvika kollisioner är att reservera den övre byten för modul-ID
och den undre byten för meddelandet:

```c
#define APP_MSG_SENSOR_SAMPLE ((mesh_app_message_type_t)0x0101u)
#define APP_MSG_SENSOR_ALERT  ((mesh_app_message_type_t)0x0102u)
#define APP_MSG_MOTOR_COMMAND ((mesh_app_message_type_t)0x0201u)
```

Använd inte samma ID för olika ändamål. Dokumentera payloadformatet för varje
ID och håll det identiskt på sändande och mottagande noder. Payloaden skickas
som råa byte och serialiseras inte automatiskt. Använd fält med fast bredd
(`uint8_t`, `uint16_t`, `int32_t` och så vidare), skicka inte pekare och
säkerställ samma struktur-layout och byteordning. Serialisera fälten
uttryckligen till en byte-array om portabilitet behövs.

## Skicka applikationsmeddelanden

Använd `mesh_comm_send_app()`:

```c
typedef struct
{
    uint8_t sensor_id;
    int32_t value;
} sensor_sample_t;

static void sensor_delivery_result(
    uint32_t message_id,
    uint8_t destination_node,
    esp_err_t result,
    void *context)
{
    (void)context;

    if (result == ESP_OK)
    {
        ESP_LOGI("SENSOR", "Meddelande %lu skickat till nod %u",
                 (unsigned long)message_id,
                 (unsigned)destination_node);
    }
    else
    {
        ESP_LOGE("SENSOR", "Meddelande %lu misslyckades: %s",
                 (unsigned long)message_id,
                 esp_err_to_name(result));
    }
}

esp_err_t sensor_send_sample(uint8_t destination_node, int32_t value)
{
    sensor_sample_t payload = {
        .sensor_id = 1,
        .value = value
    };

    return mesh_comm_send_app(
        destination_node,
        APP_MSG_SENSOR_SAMPLE,
        PRIORITY_MEDIUM,
        &payload,
        sizeof(payload),
        true,
        sensor_delivery_result,
        NULL);
}
```

Parametrar:

- `destination_node`: nod-ID; `0` betyder root.
- `app_type`: överenskommet 16-bitars ID för applikationsmeddelandet.
- `priority`: `PRIORITY_LOW`, `PRIORITY_MEDIUM` eller `PRIORITY_HIGH`.
- `payload` och `payload_size`: meddelandets innehåll och storlek i byte.
- `require_ack`: om transport-ACK ska begäras.
- `callback` och `context`: valfri callback för leveransresultat och ett
  valfritt användarvärde som skickas tillbaka till callbacken.

Payloaden kopieras till TX-kön under anropet. Därför kan avsändaren använda en
lokal variabel som payload. Maxstorleken är `MESH_COMM_MAX_PAYLOAD_SIZE`
(128 byte). TX-kön har begränsad kapacitet; om den är full köas inte
sändbegäran.

Kontrollera returvärdet direkt:

```c
esp_err_t err = sensor_send_sample(2, 234);
if (err != ESP_OK)
{
    ESP_LOGE("SENSOR", "Sändbegäran kunde inte köas: %s",
             esp_err_to_name(err));
}
```

`ESP_OK` betyder bara att meddelandet accepterades i den lokala TX-kön.
Slutresultatet kommer senare via leverans-callbacken om en callback angavs.
Om callbacken är `NULL` får applikationsmodulen inget asynkront slutresultat.

## Ta emot applikationsmeddelanden

Registrera en mottagnings-callback för applikations-ID:t:

```c
static void sensor_receive_callback(
    uint8_t source_node,
    mesh_app_message_type_t app_type,
    const uint8_t *payload,
    size_t payload_size,
    void *context)
{
    (void)context;

    if (app_type != APP_MSG_SENSOR_SAMPLE ||
        payload_size != sizeof(sensor_sample_t))
    {
        ESP_LOGW("SENSOR", "Fel meddelandetyp eller payloadlängd");
        return;
    }

    sensor_sample_t sample;
    memcpy(&sample, payload, sizeof(sample));

    ESP_LOGI("SENSOR", "Nod %u skickade sensor %u med värdet %ld",
             (unsigned)source_node,
             (unsigned)sample.sensor_id,
             (long)sample.value);
}

esp_err_t sensor_module_init(void)
{
    return mesh_comm_register_app_callback(
        APP_MSG_SENSOR_SAMPLE,
        sensor_receive_callback,
        NULL);
}
```

RX-callbacken körs i mesh-RX-tasken. Payloadpekaren är bara giltig under
callbackens körning; kopiera datan innan callbacken returnerar om den behövs
senare. Håll callbacken kort och flytta längre arbete till modulens egen task
eller kö.

Det finns en callback-plats per applikations-ID. Ett nytt
`mesh_comm_register_app_callback()`-anrop med samma ID ersätter den tidigare
callbacken. Som standard kan 16 olika applikations-ID:n registreras.

## Destinationer och ACK

- För att skicka till ett nod-ID större än noll måste mottagaren finnas i
  mesh-nätverkets peer-katalog. Annars rapporterar leverans-callbacken
  `ESP_ERR_NOT_FOUND`.
- Destination `0` betyder root. Den nuvarande implementationen stöder inte
  ACK-begäran till root; sätt `require_ack` till `false` när du skickar dit.
- Destinationsvärdet `MESH_BROADCAST_NODE_ID` används för att sända ett
  larmmeddelande till samtliga noder i nätverket.
- Vid ACK-begäran mellan noder behålls samma meddelande-ID vid omsändning.
  Nuvarande policy är högst tre försök med två sekunders ACK-timeout per
  försök.
- ACK bekräftar endast mottagning på transportnivå. Det garanterar inte att
  en applikations-callback är registrerad eller att applikationen har
  behandlat innehållet. Om applikationsbehandling måste bekräftas behövs ett
  separat applikationssvar.
- Mottagaren skickar ACK innan den anropar applikations-callbacken.

## Skicka larm till alla noder

Använd `mesh_comm_broadcast()` för `MSG_ALARM_ON` och `MSG_ALARM_OFF`.
Detta är transport-API:t för viktiga globala larm som ska uppdatera moduler
på alla noder, till exempel utrymningsskyltar.

```c
esp_err_t err = mesh_comm_broadcast(
    MSG_ALARM_ON,
    PRIORITY_HIGH,
    NULL,
    0,
    alarm_delivery_result,
    NULL);

if (err != ESP_OK)
{
    ESP_LOGE("ALARM", "Larm-sändbegäran kunde inte köas: %s",
             esp_err_to_name(err));
}
```

Återställ larmet på samtliga noder:

```c
esp_err_t err = mesh_comm_broadcast(
    MSG_ALARM_OFF,
    PRIORITY_HIGH,
    NULL,
    0,
    alarm_delivery_result,
    NULL);
```

Parametrarna för payload och leverans-callback är desamma som för
`mesh_comm_send()`. `mesh_comm_broadcast()` accepterar endast
`MSG_ALARM_ON` och `MSG_ALARM_OFF`; andra meddelandetyper returnerar
`ESP_ERR_INVALID_ARG`.

På en icke-root-nod skickas broadcast-begäran först till root-noden.
Root-noden sprider sedan meddelandet till varje registrerad peer. Mottagaren
bekräftar på transportnivå och kör sedan den registrerade callbacken.

Registrera callbacks på samma sätt som för övriga meddelandetyper:

```c
ESP_ERROR_CHECK(mesh_comm_register_callback(
    MSG_ALARM_ON,
    test_message_callback,
    NULL));

ESP_ERROR_CHECK(mesh_comm_register_callback(
    MSG_ALARM_OFF,
    test_message_callback,
    NULL));
```

## Övriga publika API-funktioner

`mesh_comm_send()` och `mesh_comm_register_callback()` är till för de
inbyggda meddelandetyperna. Använd `mesh_comm_send_app()` och
`mesh_comm_register_app_callback()` för applikationens egna meddelanden.
Återanvänd inte heartbeat, registrering, peer directory eller node status
för egna applikationsmeddelanden.

`mesh_comm_get_node_status()` returnerar den senast mottagna statusen för en
nod. Om status ännu inte har tagits emot returneras `ESP_ERR_NOT_FOUND`:

```c
mesh_node_status_t status;
esp_err_t err = mesh_comm_get_node_status(2, &status);

if (err == ESP_OK)
{
    ESP_LOGI("APP", "Nod 2 är %s", status.online ? "online" : "offline");
}
else if (err == ESP_ERR_NOT_FOUND)
{
    ESP_LOGI("APP", "Ingen status har ännu tagits emot för nod 2");
}
else
{
    ESP_LOGE("APP", "Kunde inte läsa nodstatus: %s", esp_err_to_name(err));
}
```

`mesh_comm_init()` anropas en gång av huvudprogrammet/systemintegrationen;
enskilda moduler ska inte initiera transporten.

## Checklista

1. Inkludera endast `mesh_comm.h` från mesh-kommunikationsmodulen i
   applikationsmodulen.
2. Kom överens om applikations-ID och payloadformat mellan berörda noder.
3. Registrera mottagnings-callbacken vid modulens uppstart och kontrollera
   registreringens returvärde.
4. Kontrollera sändfunktionens omedelbara returvärde.
5. Använd leverans-callback om slutresultatet behövs.
6. Validera mottaget meddelande-ID och payloadlängd innan payloaden används.
7. Använd `mesh_comm_broadcast()` endast för globala `MSG_ALARM_ON`- och
   `MSG_ALARM_OFF`-meddelanden.
8. Testa mottagning, broadcast, ACK och felhantering mellan minst två noder.
