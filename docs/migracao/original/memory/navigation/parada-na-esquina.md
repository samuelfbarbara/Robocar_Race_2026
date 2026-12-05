# Esquina: curva com placa aplicada e espera sem placa

**Escopo:** `robocar/src/robocar/navigation.py`, `robocar/config/navigation.json`, `robocar/tests/test_navigation.py`, `robocar/tests/test_closed_loop.py`, `robocar/tests/test_mission*.py`.

- **Com placa aplicada** (`set_sign` antes da chegada): o navegador passa a esquina no mesmo `update`. O passo sai em `DRIVING`, com `passed_corner` = a esquina deixada e `target` = a seguinte. Não há parada.
- **Sem placa:** ao chegar, o passo sai em `CORNER_REACHED` com `STOP_COMMAND`. Cada `update` repete isso até `set_sign`. Depois, o próximo `update` avança e guia.
- **Alvo é o ponto de virada da faixa da direita** (D40), não o eixo. Ver `faixa-da-direita.md`.
- **A placa escolhe a saída.** Placa obrigatória força a manobra. Placa de proibição tira uma manobra, e fica a de menor caminho até o próximo ponto de passagem, sem retorno e dentro da grade. Empate: `prohibition_priority`.
- **Chegada é a última posição de `waypoints`** (a largada). O passo sai em `FINISHED` quando o carro entra em `goal_tolerance_m` (0,18 m). A largada pode ficar no meio de uma rua: ela vira alvo quando a saída escolhida passa por ela.
- **Chegada não recebe placa.** `set_sign` na chegada levanta `RuntimeError`, assim como um segundo `set_sign` na mesma esquina. O estado `_sign_applied` zera ao avançar.
- **Chegada a uma esquina intermediária** usa `corner_turn_radius_m` (0,28 m).
- `set_sign` só vale em `DRIVING` ou `CORNER_REACHED`. Fora desses estados levanta `RuntimeError`.
- `loop=true` é recusado no construtor: a rota termina na chegada.
- O construtor recusa `cruise_speed_m_s` acima de `max_speed_m_s`, e `corner_speed_m_s` acima de `cruise_speed_m_s`.
- Quem decide quando chamar `set_sign` e o que fazer quando a espera estoura é a máquina da missão (`memory/mission/fsm-gotchas.md`).
