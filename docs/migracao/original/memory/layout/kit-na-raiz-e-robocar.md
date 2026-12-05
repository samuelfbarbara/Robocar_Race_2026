# Layout real do repositório

**Escopo:** `.gitignore`, `robocar/`, `_para_revisar_excluir/`, arquivos do loop na raiz.

- O kit Polaris fica na raiz do repositório (`RMA/polaris/`), sem subpasta `polaris/`. Neste projeto, `polaris/X` significa a raiz. `POLARIS.md` seção 2 descreve a subpasta; o humano definiu a raiz. Não "corrigir" o layout.
- `robocar/` é a pasta única do projeto ativo. Os comandos de teste, build e simulação rodam dentro dela.
- `robocar/firmware/trekking-firmware-ESP32/` tem repositório git próprio (remote `artur-scachetti/trekking-firmware-ESP32`). O `.gitignore` da raiz o ignora, junto com `robocar/.venv/`, `robocar/.colcon/`, `_para_revisar_excluir/`, `__pycache__/` e `.pytest_cache/`.
- Por isso o `git status` da raiz mostra só `robocar/` e `.gitignore` como novidades. Para saber se o firmware está limpo, use `git -C robocar/firmware/trekking-firmware-ESP32 status --short`.
