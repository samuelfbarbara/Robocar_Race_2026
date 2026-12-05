# DEBRIEF.md: Cycle 8, andar na faixa da direita

The explanation of the last closed cycle, written by the aide (under planner direction) for the human under `POLARIS.md` section 6.5 after the review is accepted. Rewritten at every close. Earlier debriefs are not kept: the history of all cycles is in `LOGS.md`. Natural language at the level of system logic: no code, and part names as they appear in `SYSTEM.md`.

| | |
|---|---|
| Closed | 2026-12-04 |
| Milestone | M8, completed (pending human confirmation) |

## 1. TL;DR

- O carro anda pelo centro da faixa da direita de cada rua, não pelo eixo. Nas esquinas, ele vira no encontro das duas faixas.
- No Gazebo, 7 de 7 voltas terminam em `FINISHED`, sem nenhuma invasão da faixa contrária fora dos cruzamentos. A margem até o eixo é de ~0,05 m, e a folga ao meio-fio fica entre 0,021 e 0,032 m.
- **Limites:** só o Gazebo foi testado. A margem até o eixo e a folga na curva à direita precisam ser medidas na pista (`LATER.md`).
- **Decidir:** confirmar M8.

## 2. What was built

### Faixa da direita

Cada rua tem duas faixas, separadas pelo eixo. O navegador segue o centro da faixa da direita do rumo atual, a um quarto da largura da rua do eixo: 0,25 m nas ruas de 1,0 m e 0,20 m nas de 0,8 m. Na esquina, o ponto de virada é onde a faixa da direita de chegada encontra a faixa da direita de saída. Em reta, é o centro da faixa da própria rua.

A escolha de saída não muda. As placas continuam decidindo a rota, e o custo da rota continua calculado pelos eixos. A janela de leitura da placa é medida até o ponto de virada. A largada fica no centro da faixa da direita da rua norte, rumo oeste, em y = 4,25 m, e o carro nasce ali.

### Listras e pista

Cada rua tem uma linha tracejada branca no eixo, interrompida nos cruzamentos e na rotatória. É só visual: não tem colisão, e o carro e o detector não a usam. O gerador do mundo desenha as listras numa seção marcada do arquivo da arena, e a missão herda essa seção.

As placas e o semáforo saíram do asfalto. Cada placa fica na calçada ou na borda do quarteirão, a pelo menos 0,05 m da rua, e tem posição própria em relação à esquina. O semáforo fica ao norte da rua norte, em (2,0; 4,65) m. Cada placa tem um verso opaco, para que o carro não a leia por trás.

### Verdade de campo da faixa

Há um critério novo na verdade de campo. Fora dos cruzamentos, nenhum ponto do contorno do carro pode passar do eixo da rua em que ele está. A zona de cruzamento é a interseção das duas ruas, ampliada 0,25 m para cada lado. A rotatória inteira conta como cruzamento. O relatório mostra cada invasão e a menor margem da execução, e a invasão reprova a execução com o código de saída 5, como os outros critérios.

## 3. What differs from the plan

- **Posição das placas.** A janela de 0,3 m antes a 0,6 m depois do ponto de virada não coube em todas as esquinas. A placa 2 ficou 0,55 m antes do cruzamento, porque é a única posição livre à direita. A placa 3 ficou 1,2 m depois, pelo motivo da seção 4.
- **Posição por placa e verso opaco.** Não estavam no plano. A posição de cada placa pode ser ajustada, e o verso opaco foi necessário.
- **Listras.** Entraram na seção marcada do arquivo da arena, em vez do próprio arquivo, como o plano pedia. A missão herda a seção ao ser gerada.

## 4. What we learned

- **Uma placa vista por trás também é lida.** A placa 2, com a textura espelhada, foi lida pelo carro de costas, na esquina seguinte, com profundidade curta e score alto. Como a placa mais próxima vence a votação, ela ganharia da placa certa. O verso opaco resolveu.
- **Numa perna curta, a placa logo após o cruzamento não coleta os 3 votos.** Na perna da esquina 2 à 3, de 2,0 m, o carro só alinha à faixa depois da curva à direita. Com a placa 3 a 0,58 m do cruzamento, só 2 votos entraram na janela. Colocada a 1,2 m depois, a placa coletou os votos a tempo.
- **A curva à direita tem a menor folga.** Nas execuções roteirizadas e com interface, a folga ao meio-fio ficou entre 0,021 e 0,023 m, contra o limite de 0,02 m. Nas execuções com o detector, ficou entre 0,031 e 0,032 m. A curva não ficou abaixo do raio mínimo, então o problema é a margem, não o raio.
- **Os traços do Cycle 7 violam 100 % da faixa.** Aplicado aos traços do Cycle 7, o critério novo reprova todas as amostras, com margem mediana de −0,10 m. O carro andava no eixo, como esperado. Esse é o controle do critério.

## 5. What is still open

- **Carro real:** a faixa só foi medida no Gazebo. Com a odometria do carro, que é pior, a margem de ~0,05 m até o eixo pode não bastar. É o primeiro ponto a medir na pista, com a largura real das ruas (`LATER.md`).
- **Câmera real:** as placas e o semáforo com a D435i continuam sem medição (`L-009`).
- **Falso positivo do semáforo:** o painel do semáforo gera uma leitura falsa de placa à direita, com score de 0,48, a 2,5 m da placa 1. Ela não vota, mas como é a mais próxima, pode mascarar a placa 1 nos primeiros ~0,5 m da janela.
- **Tempo da suíte:** 46 a 70 s, conforme a carga da máquina. O limite de 75 s fica apertado.

## 6. Decisions

- **D40. Faixa da direita.** O carro anda no centro da faixa da direita de cada rua, a um quarto da largura do eixo. O ponto de virada é o encontro das faixas de chegada e de saída. A escolha de saída continua pelos eixos. Pedido do humano no chat, em 2026-12-04.
