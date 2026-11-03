"""Scenario weather (S5: night / rain) and lighting.

YAML (all keys optional; no `weather:` block = keep the server's current weather, only logged):

    weather:
      label: night_rain          # used in bag names / events
      preset: HardRainNight      # any carla.WeatherParameters preset (ClearNoon, ClearNight, ...)
      precipitation: 80.0        # overrides on top of the preset (carla.WeatherParameters fields)
      street_lights: auto        # auto (on when sun below horizon) | on | off
      ego_headlights: auto       # auto (on when sun below horizon) | true | false

CARLA weather is persistent on the server, so the original weather and street-light state are
restored in restore() (called from the bridge cleanup). Without that, an S2 run after an S5 run
would silently run at night.
CARLA weather changes what the camera sees; road friction does not change (README §7).
"""

FIELDS = ('cloudiness', 'precipitation', 'precipitation_deposits', 'wind_intensity',
          'sun_azimuth_angle', 'sun_altitude_angle', 'fog_density', 'fog_distance', 'fog_falloff',
          'wetness', 'scattering_intensity', 'mie_scattering_scale', 'rayleigh_scattering_scale',
          'dust_storm')
META = ('label', 'preset', 'street_lights', 'ego_headlights')


def _presets(carla):
    W = carla.WeatherParameters
    return sorted(n for n in dir(W) if not n.startswith('_') and isinstance(getattr(W, n), W))


def _copy(carla, w):
    n = carla.WeatherParameters()
    for k in FIELDS:
        if hasattr(w, k):
            setattr(n, k, getattr(w, k))
    return n


def describe(w):
    keys = ('sun_altitude_angle', 'cloudiness', 'precipitation', 'precipitation_deposits',
            'wetness', 'fog_density')
    return ', '.join(f'{k}={getattr(w, k):.0f}' for k in keys if hasattr(w, k))


class SceneWeather:
    def __init__(self, carla, world, cfg, logger):
        self.carla, self.world, self.log = carla, world, logger
        self.cfg = cfg or {}
        unknown = set(self.cfg) - set(FIELDS) - set(META)
        if unknown:
            raise RuntimeError(f'weather: unknown keys {sorted(unknown)} '
                               f'(fields: {", ".join(FIELDS)}; meta: {", ".join(META)})')
        self.original = _copy(carla, world.get_weather())
        self.lm = None
        self.street = None
        self.street_was_on = None
        self.applied = None

    @property
    def label(self):
        return self.cfg.get('label') or self.cfg.get('preset') or 'default'

    @property
    def night(self):
        w = self.applied if self.applied is not None else self.original
        return w.sun_altitude_angle < 0.0

    def apply(self):
        carla = self.carla
        if not self.cfg:
            self.applied = _copy(carla, self.original)
            self.log.info(f'weather: unchanged (server current: {describe(self.applied)})')
            return
        if 'preset' in self.cfg:
            name = self.cfg['preset']
            if not hasattr(carla.WeatherParameters, name):
                raise RuntimeError(f'weather preset "{name}" not found. '
                                   f'available: {", ".join(_presets(carla))}')
            w = _copy(carla, getattr(carla.WeatherParameters, name))
        else:
            w = _copy(carla, self.original)
        for k in FIELDS:
            if k in self.cfg:
                setattr(w, k, float(self.cfg[k]))
        self.world.set_weather(w)
        self.applied = w
        self.log.info(f'weather "{self.label}": {describe(w)}')
        self._street_lights()

    def _street_lights(self):
        mode = str(self.cfg.get('street_lights', 'auto')).lower()
        if mode == 'auto':
            on = self.night
        elif mode in ('on', 'true'):
            on = True
        elif mode in ('off', 'false'):
            on = False
        else:
            raise RuntimeError(f'weather.street_lights must be auto|on|off, got "{mode}"')
        try:
            self.lm = self.world.get_lightmanager()
            self.street = self.lm.get_all_lights(self.carla.LightGroup.Street)
            self.street_was_on = list(self.lm.is_active(self.street))
        except Exception as e:  # noqa: BLE001  (maps without a light manager)
            self.log.warn(f'street lights: light manager unavailable ({e})')
            self.lm = None
            return
        if self.street:
            (self.lm.turn_on if on else self.lm.turn_off)(self.street)
        self.log.info(f'street lights {"ON" if on else "OFF"} ({len(self.street)} lights)')

    def headlights(self):
        """True if the ego should drive with low beams."""
        v = self.cfg.get('ego_headlights', 'auto')
        if isinstance(v, str) and v.lower() == 'auto':
            return self.night
        return bool(v)

    def restore(self):
        if not self.cfg:
            return
        self.world.set_weather(self.original)
        if self.lm is not None and self.street:
            on = [l for l, a in zip(self.street, self.street_was_on) if a]
            off = [l for l, a in zip(self.street, self.street_was_on) if not a]
            if on:
                self.lm.turn_on(on)
            if off:
                self.lm.turn_off(off)
        # drop carla.Light / LightManager handles now: if they are freed during interpreter
        # shutdown (after the client is gone) Python aborts with a GIL error (exit code -6)
        self.street, self.street_was_on, self.lm = None, None, None
        self.log.info(f'weather restored ({describe(self.original)})')
