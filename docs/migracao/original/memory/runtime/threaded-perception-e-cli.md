# Percepção em thread, CLI e modo offline: armadilhas de concorrência e tempo

**Escopo:** `robocar/src/robocar/mission/threaded_perception.py`, `robocar/src/robocar/app.py`, `robocar/src/robocar/__main__.py`, `robocar/src/robocar/offline.py`, `robocar/src/robocar/bridge/mock_esp32.py`, `robocar/tests/test_threaded_perception.py`, `robocar/tests/test_realtime.py`, `robocar/tests/test_cli.py`, `robocar/tests/test_app.py`.

- **Resultado só é entregue com quadro mais novo.** `_take_result` exige que a captura tenha avançado depois do quadro que gerou o resultado. Sem isso, uma câmera parada devolve leituras velhas e `CAMERA_STALE` sai em cerca de 2,1 s, em vez de 1,7 a 1,8 s. Não remova essa checagem para "simplificar".
- **Batimento é a prova de câmera viva.** Sem resultado pronto, cada quadro novo produz `PerceptionSample(stamp, None, None, None)`. É uma amostra válida, não uma falha de leitura.
- **Tempo `sim` anda em passos.** `_sim_sleep` espera `wait_idle` antes e depois de `clock.advance`. A `SyntheticCamera` usa meio período de controle, então há um quadro por passo. `inference_latency_s` e `camera_stall_at_s` levantam `ConfigError` no `sim`, porque o relógio simulado não tem como medi-los.
- **Tempo `real` é relativo à montagem.** O relógio é `time.monotonic() - origem`. Assim, `green_at_s`, `camera_unavailable_at_s` e `max_duration_s` valem desde a montagem, não desde o boot.
- **`close()` nunca fecha a câmera com thread viva.** O prazo total usa `time.monotonic` do sistema, não o relógio injetado. Thread travada gera `WARNING` e `close()` devolve `False`. As duas threads são `daemon`, então o processo sai mesmo assim.
- **Tratadores de sinal são restaurados.** `_run` instala `SIGINT` e `SIGTERM` só na thread principal e restaura no `finally`. Ao testar, compare `signal.getsignal` antes e depois, porque o pytest também tem tratador próprio.
- **Limpeza em `run_app` é isolada.** `stop()`, fechamento da percepção e fechamento do backend rodam cada um num `try`. Exceção do laço vira código 4, sem propagar.
- **Testes dos modos `esp32` e `ros2` rodam em processo, com peças falsas.** Nunca rode `python -m robocar --mode esp32` ou `--mode ros2` sem `--check-config`. Sem `--yes` e sem terminal, a CLI recusa, mas com terminal ela pede `SIM` e pode mover o carro.
- **`ScenarioProcessor` lê alvo e pose de outra thread.** Isso só é aceitável no harness offline, porque `Corner` e `Pose` são imutáveis e trocados por atribuição. Não reutilize o padrão no carro real.
- **Testes em tempo real dominam a suíte.** No C4, `test_realtime.py` e `test_cli.py` levaram cerca de 21 s de um total de cerca de 32 s. No C6, a suíte inteira leva cerca de 37 s. Para ver instabilidade, rode os dois em laço (cinco repetições no C4), não a suíte inteira.
