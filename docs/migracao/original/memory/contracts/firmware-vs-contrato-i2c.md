# Firmware atual vs. contrato I2C e ponte

**Escopo:** `robocar/src/robocar/bridge/`, `robocar/firmware/trekking-firmware-ESP32/include/components/i2c_general.hpp`, `PROJECT.md` seção 6.1, `LATER.md` L-004.

O contrato vale o que está em `PROJECT.md` 6.1. Não copie para cá.

- `bridge/protocol.py` é a única implementação do formato. Backend e mock usam as mesmas funções. Não crie um segundo codificador ou um segundo CRC.
- O primeiro byte de cada pacote é o registrador (`0x10` no comando, `0x01` no status) e entra no CRC-8. Uma mensagem com registrador trocado falha como erro de CRC.
- `SmbusI2cBus` usa só `i2c_rdwr` com mensagens cruas. Os métodos SMBus de bloco (`write_i2c_block_data`, `read_i2c_block_data` e similares) acrescentam um byte de comando e deslocam o pacote. Não os use.
- O mock não simula `ESTOP_ACTIVE`, `ENCODER_FAULT` nem o modo 3, porque o contrato não diz quando acendem nem o que faz o modo 3.

O header do firmware diverge do contrato em três pontos, decididos no Cycle 1:

- `enc_left` e `enc_right` são `float` no header e `int32` (ticks acumulados) no contrato. `float32` perde precisão acima de 2²⁴ ticks (D7).
- `flags` é `uint16` no header. Isso mantém os 13 bytes do status. Os bits 5 a 15 são reservados e valem zero.
- O comando não tem campo de direção, e o firmware não tem servo. Com o modo 1 não há como mandar esterço. Por isso a ponte usa o modo 2 (`ACKERMANN_V_STEER`) como padrão, e o firmware precisa implementá-lo (D8).

O firmware ainda não implementa o protocolo nem o watchdog de 250 ms. Editá-lo exige aprovação explícita (L-004). Teste a ponte contra `PROJECT.md` 6.1 e contra o mock, não contra o header.
