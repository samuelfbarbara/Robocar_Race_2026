# Firmware ESP32

O código integrado fica em [esp32/](esp32/) e usa o mesmo contrato I²C da ponte ROS. O [ZIP do firmware](trekking-firmware-ESP32.zip) traz o código adaptado e as configurações que permitem compilá-lo fora do repositório.

O perfil padrão permite testar o I²C e os encoders com os atuadores desabilitados. O perfil de atuação está documentado no [guia de gravação](esp32/README.md). Veja também o [contrato I²C](../docs/esp32.md) e o [checklist de pista](../docs/checklist-pista.md).
