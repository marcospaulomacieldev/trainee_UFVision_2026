#!/usr/bin/env bash
# =============================================================================
# log_terminal.sh
#
# Captura TUDO que aparece num terminal (incluindo sessões interativas como
# o pxh> do PX4) e salva num arquivo .txt com timestamp, dentro de
# ~/ufvision_ws/logs/.
#
# Por que usar o comando `script` (utilitário padrão do Linux) em vez de um
# simples `> arquivo.txt`:
#   - `> arquivo` só captura stdout de processos que escrevem direto nele.
#     O pxh> é um shell INTERATIVO com pseudo-terminal (TTY) — parte da sua
#     saída (prompts, cores, coisas escritas por bibliotecas que detectam
#     TTY) só aparece quando existe um terminal de verdade do outro lado.
#     Um simples redirecionamento pode ficar com buffer estranho, perder
#     linhas, ou mudar o comportamento do próprio programa (alguns
#     programas desligam recursos ao perceberem que não estão num TTY real).
#   - `script` cria um TTY "fake" que engana o programa (ele acha que está
#     num terminal normal), grava tudo que passaria na tela, e ainda deixa
#     você USAR o terminal normalmente (digitar comandos no pxh>, por
#     exemplo) enquanto grava em paralelo.
#
# USO:
#   ./log_terminal.sh <nome_do_log> <comando...>
#
# EXEMPLOS:
#   ./log_terminal.sh px4_default make px4_sitl gz_x500_mono_cam_down
#   ./log_terminal.sh px4_test_shape env PX4_GZ_WORLD=test_shape make px4_sitl gz_x500_mono_cam_down
#   ./log_terminal.sh mavros ros2 run mavros mavros_node --ros-args -p fcu_url:=udp://:14540@127.0.0.1:14557
#
# O arquivo final fica em:
#   ~/ufvision_ws/logs/<nome_do_log>_<timestamp>.txt
# =============================================================================

set -e

if [ "$#" -lt 2 ]; then
    echo "Uso: $0 <nome_do_log> <comando...>"
    echo "Exemplo: $0 px4_default make px4_sitl gz_x500_mono_cam_down"
    exit 1
fi

LOG_NAME="$1"
shift
COMMAND=("$@")

LOG_DIR="$HOME/ufvision_ws/logs"
mkdir -p "$LOG_DIR"

TIMESTAMP=$(date +%Y%m%d_%H%M%S)
LOG_FILE="$LOG_DIR/${LOG_NAME}_${TIMESTAMP}.txt"

echo "Gravando log em: $LOG_FILE"
echo "Comando: ${COMMAND[*]}"
echo "(saia normalmente do processo — Ctrl+C ou 'exit' no pxh> — para fechar o log)"
echo ""

# -q   : modo silencioso (não imprime as mensagens próprias do 'script')
# -e   : repassa o código de saída do comando interno (útil pra saber se travou)
# -c   : o comando a ser executado dentro do TTY capturado
script -q -e -c "${COMMAND[*]}" "$LOG_FILE"

echo ""
echo "Log salvo em: $LOG_FILE"
