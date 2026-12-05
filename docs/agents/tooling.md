# Narzędzia i weryfikacja

Lokalne środowisko sprawdzono w Windows i PowerShellu. Projekt jest zbudowany w C z HAL dla STM32F411CEU6 bez RTOS. Plik `.ioc` deklaruje STM32CubeMX 6.18.1 i pakiet STM32Cube FW_F4 V1.28.3.

| Narzędzie | Sprawdzona wersja lub dostęp |
| --- | --- |
| Python | 3.14.4 |
| Git | 2.51.0.windows.1 |
| Arm GNU Toolchain | GNU Tools for STM32 14.3.rel1, GCC 14.3.1, wykrywany w `C:/ST` przez `tools/build.py` |
| Unicorn / pyelftools | 2.1.4 / 0.33, dostępne w `build/test-deps` |
| Konektor i API GitHub | Wyszukiwanie i lista zgłoszeń dostępne do odczytu. Uprawnień zapisu nie weryfikowano. |
| Narzędzia ST | Obecna lokalna instalacja STM32CubeIDE z STM32CubeProgrammer CLI. Programator i płytka nie były sprawdzane. |

Polecenia zweryfikowane z katalogu głównego repozytorium:

```powershell
python tools/build.py
python tools/build.py --debug
python tools/test.py
git diff --check
```

Skrypty budują `CarStarter.elf` i `CarStarter.hex` w `build/release/` lub `build/debug/`. W razie potrzeby kompilator można wskazać przez `--gcc`. Testy uruchamiają kod ARM w Unicornie. `git diff --check` sprawdza poprawność białych znaków w zmianach. Repozytorium nie ma osobnego polecenia lint. Polecenia `gh`, `glab` i kompilator ARM nie są dostępne bezpośrednio w sprawdzonym PATH. [Przygotowanie zależności testów](../../README.md#budowanie-i-weryfikacja)

Emulacja obejmuje logikę firmware i zamienniki peryferiów. Przed wgraniem wskaż docelową płytkę i właściwy artefakt. Polaryzację i czasy PB9/PA15, kalibrację ADC, W25Q64, łączność z Root i wybudzanie sprawdzaj na sprzęcie według [README](../../README.md#budowanie-i-weryfikacja).
