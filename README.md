# ✈️ RADAR 360 — ESP32-S3 Realtime ADS-B Radar & Live Weather

Realtime aircraft radar and weather radar firmware for the **ESP32-4848S040 (4.0" 480×480 RGB touch display)**.
You can change the airport, map and display options from the **touchscreen** or from a **web console with a live preview**. Firmware can be updated over Wi-Fi.

> **This is a fork of [kojang07/Radar-360](https://github.com/kojang07/Radar-360).**
> It adds an English interface, Swiss defaults, a plane details screen with photos and routes, pinch-to-zoom, satellite maps, live sessions that go easy on the free ADS-B services, recording and replay, support for your own ADS-B receiver, a scrollable on-screen settings menu and several fixes. See [What's new in this fork](#-whats-new-in-this-fork).

---

## 📸 Screenshots

Real screenshots taken from the device with the built-in screenshot download.

<table>
  <tr>
    <td align="center"><img src="images/radar-dark-map.jpg" width="320" alt="Flight radar on the dark map"><br><sub>Flight radar on the dark map, with the nearest plane highlighted</sub></td>
    <td align="center"><img src="images/radar-road-map.jpg" width="320" alt="Flight radar on the road map"><br><sub>The same view on the Google road map</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="images/plane-details.jpg" width="320" alt="Plane details page"><br><sub>Tap a plane: photo, airline, aircraft and route with full airport names</sub></td>
    <td align="center"><img src="images/pinch-zoom.jpg" width="320" alt="Pinch-to-zoom on Zurich airport"><br><sub>Pinch-to-zoom (11×) on the planes at Zurich airport</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="images/radar-sweep.jpg" width="320" alt="Radar sweep"><br><sub>The radar sweep with 5 km rings</sub></td>
    <td></td>
  </tr>
</table>

---

## 🆕 What's new in this fork

### English everywhere
* The web console, on-screen text, pop-ups and messages are in English.
* Map labels on the Google map style are in English instead of Korean.

### Swiss defaults
* On first start the screen sets itself to **Benglen (near Zurich)** with Swiss time (summer time handled automatically), a 40 km radius and metric units (m, km, km/h).
* **Zurich (LSZH)** and **Geneva (LSGG)** presets were added to the on-screen location picker and the web console, and both airports show as markers on the map.
* Summer time is now correct for the Paris, London and New York presets. The clock used to be stuck on Seoul time.
* To use your own location, pick **Home / custom** in the web console and enter your coordinates.

### Nearest plane card
* A large card in the bottom-left shows the closest plane:
  * Flight number and airline (e.g. `SWR178  Swiss`)
  * Aircraft type and registration (e.g. `Airbus A220-300  HB-JCA`)
  * Height, climbing (`UP`) or descending (`DN`), distance and direction from home, and speed
* That plane gets a white circle around it on the radar.
* Fixed a bug where the closest plane could be missing: the screen now keeps the **24 closest** aircraft, not the first 24 the server returned.

### Tap a plane for details
* Tap any plane on the radar, or the nearest-plane card, to open a full-screen details page:
  * A **photo of that exact aircraft**, found by its registration
  * Flight number, airline, aircraft type and registration
  * **FROM** and **TO** with full airport names, city and country (e.g. `London Heathrow Airport, London, United Kingdom (LHR)`)
  * Live height, distance and speed, still updating while the page is open
* Tap anywhere to go back to the radar.
* **Auto Info:** when a different plane becomes the nearest, its details page opens on its own for a few seconds, then the radar comes back. Set it to Off, 5, 8, 10, 15, 20 or 30 seconds under **SET → DATA → Auto Info** or in the web console's Radar tab (default 8 s). It won't interrupt while someone is touching the screen, zoomed in or in a menu, and each plane pops up at most once every 10 minutes.
* Route, aircraft and photo data come from [adsbdb](https://www.adsbdb.com/). Photos are hosted on [airport-data.com](https://www.airport-data.com/).
* A small thumbnail is shown first and swapped for the full-size photo when it arrives.
* **Optional prefetch:** with **Prefetch 3** turned on (SET → DATA, off by default), the three nearest planes are looked up in the background and cached (up to 12 planes), so their details appear almost instantly.

### Radius and rings
* The radius now goes down to **5 km**. The `<` and `>` buttons under SET step through 5, 10, 15, 20, 30, 40, 50, 75, 100, 150 and 200 km. The web console accepts any value from 5 to 200 km.
* The **outer ring matches your radius exactly**, with inner rings at quarters (e.g. 2.5, 5 and 7.5 km for 10 km) and a label on the outer ring. Only planes inside the ring are shown.
* The map keeps zooming in down to 5 km, so you can see streets and runways.
* Fixed: changing the radius while the screen was fetching plane data used to skip the map reload.

### Live on demand (kinder to the free ADS-B services)
* By default the screen no longer asks the ADS-B services for planes around the clock. **Tap the top-left box ("TAP FOR LIVE")** to start a live session: planes update every 5 seconds for 30 minutes (configurable: 10–120 min), and the box counts down (`LIVE 29m`). Tap it again to restart the timer.
* One session is about 360 requests, instead of roughly 8,600 a day when polling every 10 seconds nonstop. A session starts automatically after power-on.
* Prefer the old behaviour? Set **Aircraft data → ALWAYS** under SET → DATA, or **Always live** in the web console's Radar tab.
* If all three services fail, the screen waits longer before each retry (up to 5 minutes) instead of hammering them.
* Requests identify themselves as `Radar360/<version>` with a link to this repo (map tiles, weather and photos too).
* Looking up routes and photos for the 3 nearest planes in advance is now **off by default** (details load when you tap). Turn on **Prefetch 3** (SET → DATA or the web console) for faster taps.

### Local receiver (your own antenna)
* If you run your own ADS-B receiver (an RTL-SDR stick with **readsb**, **dump1090-fa** or **tar1090**, e.g. on a Raspberry Pi), the screen can read planes straight from it over your Wi-Fi: no online services, no request limits, updates every 2 seconds.
* In the web console's Radar tab set **Aircraft data → Local receiver** and enter the address of its `aircraft.json` (the `http://` is optional). On the screen, SET → DATA → Aircraft data cycles ON DEMAND → ALWAYS → LOCAL. Examples:
  * tar1090 / readsb: `192.168.1.50/tar1090/data/aircraft.json`
  * dump1090-fa: `192.168.1.50/dump1090-fa/data/aircraft.json`
  * readsb's own web server: `192.168.1.50:8080/data/aircraft.json`
* Use the receiver's IP address (`.local` names may not resolve on the ESP32). The top-left box shows `LOCAL` and the plane count. Recording and replay keep working.
* Aircraft type and registration only appear if your receiver adds them (readsb with its aircraft database does). Routes and photos still come from adsbdb when you tap a plane.

### Recording & replay between sessions
* During live sessions the screen saves a snapshot of the planes **every 30 seconds** to its own flash (the unused FAT partition, about 3.4 MB for a full day, one file per hour).
* Between sessions it **replays the most recent recording for the same time of day** (up to a week old). Airline schedules repeat almost daily, so the screen stays alive without asking the ADS-B services for anything. Planes glide along their recorded track and speed.
* A yellow **`REPLAY - recorded Tue 03.12 16:02`** label under VIEW/SET makes clear the planes aren't live. Auto Info doesn't pop up for replayed planes.
* The recording fills up as you use live sessions. To fill it faster, set **Bg sample** under SET → DATA (or **Background sample between sessions** in the web console) to every 2, 5 or 10 minutes. That's still far fewer requests than polling nonstop.
* Recording, replay and **Delete recordings** are under SET → DATA and in the web console's Radar tab. Recordings made at a different location preset are not replayed.
* The first start after installing this version formats the storage partition, which can take a few extra seconds.

### Satellite maps
* Two new map styles next to DARK GRAY and ROADMAP:
  * **SATELLITE:** worldwide satellite imagery from [Esri World Imagery](https://www.arcgis.com/home/item.html?id=10df2279f9684e4a9f6a7f08febac2a9).
  * **SWISS PHOTO:** high-resolution aerial photos of Switzerland from [swisstopo SWISSIMAGE](https://www.swisstopo.admin.ch/en/orthoimage-swissimage-10). Outside Switzerland it falls back to Esri satellite.
* Pick them with `<` `>` next to **Map Style** under SET → RADAR, or in the web console's Radar tab. Both are darkened a little so planes and labels stay readable.

### Pinch-to-zoom
* **Pinch** with two fingers to zoom in on a cluster of planes (down to about 0.8 km across) and back out.
* **Drag** with one finger to look around while zoomed in.
* A yellow **HOME** button appears while zoomed. Tap it to return to the normal view. The screen also returns there on its own after 90 seconds without touch.
* Taps now register when you lift your finger, so the screen can tell a tap from a drag. Holding a button no longer repeats it.

### Screenshots from the device
* The web console has a **Download screenshot of the real screen** button, or open `http://radar.local/screenshot.bmp` directly.
* It saves exactly what the display shows (480×480 BMP), on any screen. The display pauses for a few seconds while it's sent.
* The screenshots above were taken this way.

### Build fixes
* Works around a GCC internal compiler error in `drawRadarFrameToCanvas` by compiling that function with `-O1`. If you still get the crash, search for `optimize ("O1")` and change it to `"O0"`.
* The web console's settings handler is also compiled with `-O1` for the same reason.
* The ESP32 compiler occasionally crashes with "internal compiler error" at random when it builds several files at once. If that happens, just click Upload again.
* Renamed an internal variable that clashed with ArduinoJson.

---

## ✨ Features

### 1. 🛫 Flight radar
* **Realtime ADS-B data:** queries `adsb.lol`, `adsb.fi` and `airplanes.live` in turn, so if one source fails the next is tried. By default only during live sessions (see above), or from your own receiver.
* **Dimmed background maps:** **ArcGIS Dark Gray**, **Google Roadmap**, **Esri satellite** or **swisstopo aerial photos** (Switzerland), darkened so planes and radar info stand out.
* **Rotating aircraft icons with labels:** each plane's icon turns with its heading and shows a heading vector, callsign, type, altitude (`ft`/`m`), speed (`kt`/`km/h`) and distance.
* **Airport presets:** Benglen, Zurich, Geneva, London, Paris, Frankfurt, Incheon, Busan, Jeju, Tokyo Narita and Haneda, Singapore, Hong Kong, Bangkok, Dubai, Sydney, New York and Los Angeles, plus custom latitude/longitude.

### 2. 🌦️ Weather view
* **No API key needed:** uses Open-Meteo for temperature, feels-like, humidity, cloud cover, precipitation, wind direction/speed/gusts, pressure and a **3-day forecast (Today / Tmrw / Day 3)**, refreshed every 10 minutes.
* **RainViewer rain radar:** the latest rain radar is overlaid on the dimmed map at full brightness.
* **Mini weather card:** a small temperature, humidity, wind and pressure card in the bottom-left of the radar screen. When there's a plane nearby, the nearest-plane card takes its place.

### 3. 👆 Touch UI (GT911)
* **`[VIEW]` button:** switches between flight radar and weather view.
* **`[SET]` button:** a four-tab settings screen (`RADAR` / `WEATHER` / `DATA` / `SYSTEM`). Each tab is a list you can **drag up and down to scroll**, so every setting is available on the screen: map style, radius, units, labels, altitude limits, weather card items, live sessions, recording and replay, Auto Info, brightness and more. Changes apply after **SAVE & APPLY**; CANCEL undoes them.
* **Location name (bottom right):** tap it to open a 3×3 location picker. The map, aircraft, weather and time zone switch to the chosen location right away.

### 4. 🌐 Web console with live 480×480 preview
* **Setup hotspot:** if Wi-Fi isn't set up, or can't connect within 15 seconds, the screen opens a `RADAR-360-Setup` hotspot at `http://192.168.4.1`.
* **Address and IP:** once connected, the radar screen and the web console's `Network` tab show **`http://radar.local`** and the device's IP address. If `radar.local` doesn't work on your network, use the IP address.
* **Settings preview:** a 480×480 canvas at the top of the web console shows a simulated view of your settings before you save.
* **Screenshot download:** saves what the real display is showing (see above).

### 5. 🔄 Wireless firmware updates (GitHub OTA / local `.bin`)
* **GitHub OTA:** in the web console's `System` tab, **Check GitHub → Update Now** installs the latest firmware from GitHub Releases.
* **Local `.bin` upload:** pick a compiled `.bin` file in your browser to update.

> In this fork, **Check GitHub** looks at this repository's [`version.json`](version.json), so it only offers this fork's own releases, never the original firmware. If you fork it again, change `GITHUB_VERSION_URL` to your own repository (see below).

---

## 🛠️ Hardware

| Item | Spec |
| :--- | :--- |
| **Board** | ESP32-4848S040 (ESP32-S3), e.g. Guition ESP32-S3-4848S040 |
| **Display** | 4.0" 480×480 RGB TFT LCD (ST7701S, PCLK 6 MHz for stability) |
| **Touch** | GT911 capacitive touch (I2C SDA=`19`, SCL=`45`, Addr=`0x5D`) |
| **Memory** | 16 MB flash / 8 MB OPI PSRAM |
| **Power** | A **5 V 2 A or better** adapter and a short USB cable (50 cm or less) |

---

## 📦 Libraries

Install these two libraries from the Arduino IDE **Library Manager**:

1. **LovyanGFX** (by lovyan03)
2. **ArduinoJson** (by Benoit Blanchon). *v6 and v7 both work.*

You also need the **esp32** board package by Espressif Systems, from the **Boards Manager**.

---

## ⚙️ Arduino IDE board settings

> ⚠️ The `PSRAM` and `Partition Scheme` settings are required for **OTA updates** and the **480×480 screen buffer**.
> These options appear in the main **Tools** menu (not inside the Board submenu) once `ESP32S3 Dev Module` is selected. If they're missing, try **Tools → Reload Board Data** or restart Arduino IDE.

| Setting | Value | Notes |
| :--- | :--- | :--- |
| **Board** | `ESP32S3 Dev Module` | |
| **Flash Size** | `16MB (128Mb)` | |
| **Flash Mode** | `DIO` | |
| **PSRAM** | `OPI PSRAM` | **Required** (sprites and map buffer). If wrong, the screen stays black or keeps restarting. |
| **Partition Scheme** | `16M Flash (3MB APP/9.9MB FATFS)` | **Required.** The default leaves only ~1.3 MB, which gives a "Sketch too big" error. `No OTA` disables updates. |
| **Upload Speed** | `115200` | Recommended for reliable uploads |

The sketch must be in a folder with the same name: `radar-360/radar-360.ino`. Open that file in Arduino IDE and click **Upload**.

---

## 🚀 Publishing your own OTA updates

1. At the top of the sketch, `GITHUB_VERSION_URL` must be the raw address of the `version.json` in your own repository. In this fork it's `https://raw.githubusercontent.com/crumhorn/Radar-360/main/version.json`.
2. For a new release, **raise the version number** at the top of the code, e.g. `#define FW_VERSION "1.1.0"`. Then in Arduino IDE use **Sketch → Export Compiled Binary** to create the `.bin` file.
3. Create a new release in your repository's **Releases** (e.g. `v1.1.0`) and attach the `.bin` file.
4. Update `version.json` at the top of the `main` branch as shown below. The `version` must match `FW_VERSION` in the code, without the `v`.

```json
{
  "version": "1.1.0",
  "url": "https://github.com/YOUR-USERNAME/YOUR-REPO/releases/download/v1.1.0/radar-360.ino.bin"
}
```

---

## 🙏 Credits

Original firmware by [kojang07](https://github.com/kojang07): **[kojang07/Radar-360](https://github.com/kojang07/Radar-360)**.
Aircraft data from [adsb.lol](https://adsb.lol/), [adsb.fi](https://adsb.fi/) and [airplanes.live](https://airplanes.live/). Routes and aircraft details from [adsbdb](https://www.adsbdb.com/), photos from [airport-data.com](https://www.airport-data.com/), maps from Esri, Google and [swisstopo](https://www.swisstopo.admin.ch/), weather from [Open-Meteo](https://open-meteo.com/) and rain radar from [RainViewer](https://www.rainviewer.com/).
