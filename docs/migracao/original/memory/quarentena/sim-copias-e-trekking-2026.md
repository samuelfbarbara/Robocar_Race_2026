# Cópias de sim/ vs. repositório Trekking_2026

**Escopo:** `robocar/sim/**`, `robocar/src/robocar/navigation.py`, `robocar/config/navigation.json`.

- A quarentena `_para_revisar_excluir/` (com o repositório original `Trekking_2026`) não está mais na raiz do repositório nem em `..` desde o planejamento do Cycle 5 (2026-12-03). Foi retirada pelo humano, fora dos ciclos. Não a recrie, não a procure e não dependa dela. As verificações antigas (`git -C _para_revisar_excluir/... status`, contagem de 6224 arquivos do Cycle 1) não valem mais.
- `robocar/sim/**` é a única cópia do simulador que importa agora. Edite-a direto.
- `robocar/src/robocar/navigation.py` foi reescrito no Cycle 2 (`CircuitNavigator`) e não tem relação com o programa original.
- A geometria da arena vem de `config/navigation.json`, que é a fonte do navegador. Não há mais duas fontes para o grafo.
- O modelo do carro tem duas fontes: o URDF em `sim/robot_description/urdf/robot.urdf.xacro` e `config/vehicle*.json`. O raio da roda é 0,0325 m nas duas desde o Cycle 5 (`L-006`). Uma mudança em uma não chega à outra; mude as duas juntas.
