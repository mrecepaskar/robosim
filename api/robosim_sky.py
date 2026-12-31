#!/usr/bin/env python3
"""The sky of a real place at a real time: weather, clouds, temperature, wind and the sun.

usage: robosim sky PLACE|LAT,LON [--date YYYY-MM-DD] [--hour H] [--typical | --draw SEED] [--set] [--json]

With a date that is over it is the record of that day (ERA5, from archive-api.open-meteo.com: this one request, with the coordinates and the date,
is the only thing that is sent). Without a date, or with --typical, it is what is usual there in this month at this hour; --draw takes one of the
real hours of such months by chance, the same one for the same SEED: other weather for every flight of a data set. Neither needs the internet.
With --set the robosim that runs gets this sky. Else the words for its services are printed.

The kinds of clouds are not in any record: they are concluded from the cover at three heights, the rain, the temperature, the humidity, the wind
and the hour, as docs/clouds.md tells."""
import argparse
import datetime
import json
import math
import random
import sys
import urllib.error
import urllib.request
from pathlib import Path

TABLE = Path(__file__).resolve().parent / "climates.json"
ARCHIVE = "https://archive-api.open-meteo.com/v1/archive"
# As in the table, one hour: degrees Celsius, percent, mm in the hour before, cm of snow in it, code of the WMO, hPa at the ground, percent of the
# sky three times, m/s, degrees from north.
FIELDS = ("temperature_2m", "relative_humidity_2m", "precipitation", "snowfall", "weather_code", "surface_pressure", "cloud_cover_low", "cloud_cover_mid",
          "cloud_cover_high", "wind_speed_10m", "wind_direction_10m")


class Failed(Exception):
    pass


def climates():
    return json.loads(TABLE.read_text())


def far(a, b):
    """Kilometres between two (latitude, longitude)."""
    p, q = math.radians(a[0]), math.radians(b[0])
    c = math.sin(p) * math.sin(q) + math.cos(p) * math.cos(q) * math.cos(math.radians(a[1] - b[1]))
    return 6371 * math.acos(max(-1, min(1, c)))


def where(place):
    """(latitude, longitude, name of the nearest place of the table, kilometres to it) of "Ankara", "39.9,32.9" or (39.9, 32.9)."""
    all_ = climates()["places"]
    if isinstance(place, str) and "," not in place:
        found = [n for n in all_ if n.lower() == place.strip().lower()]
        if not found:
            raise Failed(f"no climate for {place}; give LATITUDE,LONGITUDE or one of: {', '.join(all_)}")
        return (*all_[found[0]]["at"], found[0], 0)
    try:
        lat, lon = (float(v) for v in (place.split(",") if isinstance(place, str) else place))
    except ValueError:
        raise Failed(f"{place} is not LATITUDE,LONGITUDE in degrees") from None
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise Failed("a latitude goes from -90 to 90, a longitude from -180 to 180")
    # 10 degrees nearer to a pole changes the climate more than 10 degrees along it.
    name = min(all_, key=lambda n: far((lat, lon), all_[n]["at"]) + 150 * abs(abs(lat) - abs(all_[n]["at"][0])))
    return lat, lon, name, far((lat, lon), all_[name]["at"])


def recorded(lat, lon, date, hour):
    """The hour as it was, by the reanalysis ERA5."""
    url = (f"{ARCHIVE}?latitude={lat:.3f}&longitude={lon:.3f}&start_date={date}&end_date={date}&hourly={','.join(FIELDS)}&wind_speed_unit=ms&timezone=auto")
    try:
        with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "robosim"}), timeout=30) as answer:
            table = json.loads(answer.read(1 << 20))["hourly"]
        row = [table[f][min(int(hour), 23)] for f in FIELDS]
    except (OSError, ValueError, KeyError, IndexError) as error:
        raise Failed(f"no record of {date} from {ARCHIVE.split('/')[2]}: {error}") from None
    if any(v is None for v in row):
        raise Failed(f"{date} is not in the record yet: it is about five days behind")
    return row


def usual(name, month, hour, draw=None):
    """One real hour of such a month: the most ordinary one, or one by chance."""
    rows = climates()["places"][name]["hours"][month - 1][int(hour) % 24 // 3]
    return rows[0] if draw is None else random.Random(f"{draw} {name} {month} {int(hour) // 3}").choice(rows)


def sky_of(row, month, hour, lat):
    """What the services of robosim take for such an hour: {"weather": {...}, "temperature": {...}, "wind": {...}, "clouds": {...}}."""
    t, wet, fall, snowfall, code, pressure, low, mid, high, blows, comes = row
    low, mid, high, humidity = low / 100, mid / 100, high / 100, wet / 100
    g = math.log(max(humidity, .05)) + 17.62 * t / (243.12 + t)
    base = min(max(125 * (t - 243.12 * g / (17.62 - g)), 150), 3500)  # where rising air makes a cloud
    summer = .5 + .5 * math.cos(2 * math.pi * (month - 7 + (6 if lat < 0 else 0)) / 12)
    # How much the ground heats the air: in the afternoon, in summer, not when it blows hard.
    heat = (.25 + .75 * summer) * max(math.sin(math.pi * (hour - 7) / 12.5), 0) if 7 < hour < 19.5 else 0
    thunder = code >= 95 or fall >= 4 and t > 17 and heat > .3
    foggy = code in (45, 48) or wet >= 98 and low > .8 and blows < 2.5 and fall < .1
    clouds, weather = {}, {"visibility": 0, "rain": 0, "snow": 0, "snow_cover": 0, "wet": 0}

    def add(kind, cover, at=None):
        if cover >= .04:
            clouds[kind] = round(min(cover, 1), 2)
            if at is not None:
                clouds[kind + ".base"] = round(at)

    if fall > .05:
        snowy = snowfall > 0
        weather["snow" if snowy else "rain"] = round(max(fall * (3 if thunder else 1), .2), 1)  # the mean of an hour; a shower lasts a part of it
        weather["snow_cover" if snowy else "wet"] = 1
    if foggy:
        weather["visibility"] = 300 if wet >= 99 else 800
        add("stratus", max(low, .9), 150)
    elif thunder:
        add("cumulonimbus", max(low, mid, .5) * .6, base), add("nimbostratus", max(low, mid, .5), base), add("cumulus_fractus", .25)
    elif fall >= .4:
        if heat > .45 and low < .85: add("cumulus_congestus", max(low, .4), base)
        else: add("nimbostratus", max(low, mid, .9)), add("cumulus_fractus", .25)
    # What falls comes out of something, also when the record, a mean of 25 km, has little there.
    elif fall > .05 and heat > .25 and low < .85: add("cumulus_congestus", max(low, .3), base)
    elif fall > .05 and low < .6: add("nimbostratus", max(low, mid, .85))
    elif low >= .85: add("stratus" if base < 500 else "stratocumulus", low, max(base, 250))
    elif heat > .25 and base > 350:
        deep = heat * (1.2 if mid > .3 else 1)
        kind = "cumulus_radiatus" if blows > 6.5 and .15 < low < .6 else "cumulus_humilis" if deep < .45 or low < .2 else "cumulus_congestus" if deep > .85 and low > .45 else "cumulus_mediocris"
        add(kind, low, base)
    else: add("stratocumulus_undulatus" if blows > 7 else "cumulus_fractus" if low < .15 else "stratocumulus", low, max(base, 500))
    if "cumulonimbus" not in clouds and "nimbostratus" not in clouds:
        if mid > .85: add("altostratus", mid)
        elif summer > .5 and hour < 11 and mid > .15 and wet > 55: add("altocumulus_castellanus", mid)
        elif blows > 7: add("altocumulus_undulatus", mid)
        else: add("altocumulus_floccus" if mid < .3 else "altocumulus", mid)
        if high > .8: add("cirrostratus", 1)
        elif high > .5: add("cirrus_spissatus" if heat > .6 else "cirrus_fibratus", high)
        elif high > .25: add("cirrus_uncinus" if blows > 4 else "cirrus_fibratus", high)
        else: add("cirrocumulus" if mid > .3 else "cirrus_fibratus", high)
    if not foggy and fall <= .05 and wet > 88: weather["visibility"] = 6000
    weather["season"] = month + .5
    return {"weather": {**weather, **({} if clouds else {"clouds": 0})},
            "temperature": {"ground": round(t, 1), "humidity": round(humidity, 2), "pressure": round(min(max(pressure_at_sea(pressure, row), 850), 1090), 1),
                            "month": month, "hour": round(hour, 2), "sun": True, "latitude": round(lat, 2)},
            "wind": {"speed": round(blows, 1), "direction": round(comes) % 360},
            "clouds": clouds or {"auto": True}}


def pressure_at_sea(pressure, _row):
    """The ground of the table lies at some height, but a world has a height of its own: only what weather changes counts."""
    height = 44330 * (1 - (pressure / 1013.25) ** .1903)
    return 1013.25 if height > 250 else pressure


def sky(place, date=None, hour=12, draw=None, typical=False, month=None):
    """The sky there and then, and a sentence about where it comes from."""
    lat, lon, name, away = where(place)
    if not 0 <= hour < 24:
        raise Failed("an hour goes from 0 to 23.99")
    day = datetime.date.fromisoformat(date) if date else None
    month = month or (day or datetime.date.today()).month
    if day and not typical and draw is None:
        if day >= datetime.date.today():
            raise Failed(f"{date} is not over; --typical tells what is usual there in such a month")
        row, about = recorded(lat, lon, day.isoformat(), hour), f"the record (ERA5) of {day.isoformat()}, {int(hour)} h, at {lat:g}, {lon:g}"
    else:
        # Beyond the equator July is winter.
        other = lat * climates()["places"][name]["at"][0] < 0 and abs(lat) > 12
        row = usual(name, (month + 5) % 12 + 1 if other else month, hour, draw)
        about = f"{'usual' if draw is None else 'one of the skies'} in month {month} at {int(hour)} h in the climate of {name}" + (f", {away:.0f} km away" if away > 30 else "")
    return sky_of(row, month, hour, lat), about


def words(wanted):
    return " ".join(f"{k}={('no', 'yes')[v] if isinstance(v, bool) else v}" for k, v in wanted.items())


def main():
    ask = argparse.ArgumentParser(prog="robosim sky", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, usage=argparse.SUPPRESS)
    ask.add_argument("place", nargs="?")
    ask.add_argument("--date")
    ask.add_argument("--month", type=int, choices=range(1, 13))
    ask.add_argument("--hour", type=float, default=12)
    ask.add_argument("--typical", action="store_true")
    ask.add_argument("--draw")
    ask.add_argument("--set", action="store_true")
    ask.add_argument("--json", action="store_true")
    if len(sys.argv) > 1 and sys.argv[1].startswith("-") and sys.argv[1][1:2].isdigit():
        sys.argv.insert(1, "--")  # a place south of the equator
        sys.argv[1:] = sys.argv[3:] + sys.argv[1:3]
    want = ask.parse_args()
    if not want.place:
        print(__doc__, "\nPlaces of the table:", ", ".join(climates()["places"]))
        return
    try:
        got, about = sky(want.place, want.date, want.hour, want.draw, want.typical, want.month)
    except (Failed, ValueError) as error:
        sys.exit(f"sky: {error}")
    if want.json:
        print(json.dumps({"about": about, **got}))
        return
    print(f"{about}:")
    for what, wanted in got.items():
        print(f"  {what}: {words(wanted)}")
    if want.set:
        import robosim_mcp as mcp
        try:
            sim = mcp.session()
            for what, wanted in got.items():
                mcp.told(sim, what, words(wanted))
        except mcp.Failed as error:
            sys.exit(f"sky: {error}")
        print("robosim has this sky now")


if __name__ == "__main__":
    main()
