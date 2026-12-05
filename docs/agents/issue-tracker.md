# Zgłoszenia

Tracker projektu to GitHub Issues w repozytorium `waweroit/STM32_16.NRF24L01-_F411_CarStarter` wskazywanym przez `origin`. [GitHub Issues dla CarStartera](https://github.com/waweroit/STM32_16.NRF24L01-_F411_CarStarter/issues)

- Odczyt i lista przez kartę Issues, konektor GitHub (`search_issues`, `fetch_issue`) albo publiczne żądania GET do API GitHub. Sprawdzono dostęp do repozytorium i listy zgłoszeń.
- Tworzenie i aktualizacja przez kartę Issues albo akcje konektora GitHub (`create_issue`, `update_issue`, akcje etykiet i komentarzy), jeśli użytkownik zleci publikację lub zmianę i połączenie ma wymagane uprawnienia.
- Zależności zapisuj jako powiązania blokujące GitHub, kiedy wybrana metoda obsługuje tę operację. W pozostałych przypadkach podaj w treści `Zablokowane przez #123` albo pełne odnośniki do zgłoszeń w innych repozytoriach.
- Triage zewnętrznych pull requestów jest wyłączony w tym przepływie. Zgłoszenia spoza projektu można przytoczyć jako kontekst.
- Jeśli potrzebny jest lokalny szkic przed publikacją, zapisz go w `.scratch/<temat>/spec.md`, a zadania w `.scratch/<temat>/issues/<NN>-<slug>.md`, po jednym zadaniu na plik ze statusem i blokującymi identyfikatorami.

Etykiety i statusy opisano w [triage-labels.md](triage-labels.md).
