import random
import math

# Lista das plataformas únicas
plataformas = [
    'Plataforma_Circulo',
    'Plataforma_Triangulo',
    'Plataforma_Quadrado',
    'Plataforma_Hexagono',
    'Plataforma_Pentagono',
    'Plataforma_Seta',
    'Plataforma_Cruz',
    'Plataforma_Estrela'
]

RAIO_CIRCUNFERENCIA = 3.5

# Carrega o template
try:
    with open("trainee_base.sdf", "r") as f:
        base = f.read()
except FileNotFoundError:
    base = "<world> ... </world>"

includes = []

# --- Embaralha para sortear qual plataforma vai em cada posição ---
itens = plataformas.copy()
random.shuffle(itens)

# --- Item central fixo (0,0) ---
item_central = itens[0]
itens_circulo = itens[1:]

# --- Gera as posições fixas na circunferência, uma a cada (360 / N) graus ---
n_circulo = len(itens_circulo)
angulo_passo = (2 * math.pi) / n_circulo
posicoes_circulo = []
for i in range(n_circulo):
    angulo = i * angulo_passo
    x = RAIO_CIRCUNFERENCIA * math.cos(angulo)
    y = RAIO_CIRCUNFERENCIA * math.sin(angulo)
    posicoes_circulo.append((x, y))

todas_posicoes = [(item_central, (0.0, 0.0))] + list(zip(itens_circulo, posicoes_circulo))

for i, (nome_plataforma, (x, y)) in enumerate(todas_posicoes, start=1):

    z = 0.05
    yaw = random.uniform(0, 6.2832)

    # Inclinações (8% de chance)
    if random.random() < 0.08:
        roll = random.uniform(-0.2, 0.2)
        pitch = random.uniform(-0.2, 0.2)
    else:
        roll = 0
        pitch = 0

    includes.append(f"""
    <include>
      <uri>model://{nome_plataforma}</uri>
      <name>base_{i}</name>
      <pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>
    </include>
    """)

# Montagem final do arquivo
saida = base.replace(
    "</world>",
    "\n".join(includes) + "\n</world>"
)

with open("trainee.sdf", "w") as f:
    f.write(saida)

print("---------------------------------------------------")
print(f"{len(todas_posicoes)} plataformas posicionadas.")
print(f"Central (0,0): {item_central}")
print(f"Circunferência de {RAIO_CIRCUNFERENCIA}m com {n_circulo} posições.")
print("---------------------------------------------------")
