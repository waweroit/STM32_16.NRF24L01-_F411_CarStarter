# Domena CarStartera

Repozytorium ma jeden kontekst domenowy. CarStarter to firmware STM32F411CEU6 bez RTOS, które steruje rozruchem i gaszeniem oraz raportuje stan do zewnętrznego węzła Root.

- README opisuje zachowanie, sprzęt i sposób weryfikacji. Plik konfiguracyjny zawiera wartości kompilowane do programu. Przy analizie konkretnej płytki odczytaj aktywne progi, ponieważ mogą pochodzić z W25Q64 albo RAM. [README projektu](../../README.md) · [Konfiguracja firmware](../../Core/Inc/CarConfig.h)
- Kontrakt z Root opisuje typy wiadomości, format danych i wyniki. `READY` oznacza okno na komendę. AutoACK potwierdza ramkę radiową, `ACCEPTED` przyjęcie sekwencji, a `STARTED` potwierdzenie rozruchu przez ważny pomiar napięcia. `START_FAILED` oznacza upływ czasu bez takiego potwierdzenia. [Kontrakt z Root](../../Integration/ROOT_PROTOCOL.md)
- Mów o zasilaniu kluczyka (`CarKeyPower`, PB9) i impulsie przycisku (`StartEngineStopCarButton`, PA15) jako o dwóch oddzielnych sygnałach. Przy opisie pomiarów podaj punkt pomiarowy i zbocza. Przy diagnozie komunikacji podaj ID żądania oraz rozróżnij wynik radiowy i aplikacyjny.

Nie ma osobnego glosariusza ani katalogu ADR. Gdy kontrakt, kod i pomiar są rozbieżne, zapisz oczekiwane zachowanie według dokumentacji, aktualne zachowanie według kodu i builda oraz wynik sprzętowy. Zmianę formatu wiadomości sprawdzaj w obu firmware’ach.
