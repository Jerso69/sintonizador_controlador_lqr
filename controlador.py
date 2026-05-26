import numpy as np
import control as ct

# ====================================================
# 1. PARÂMETROS DA PLANTA 
# ====================================================
Ts = 0.01  # Tempo de amostragem (10ms)

Ad = np.array([
    [0.9674186971,  0.0000722515, -0.0031540712],
    [0.0000910280,  0.3773350032,  0.0019191017],
    [0.0813853026, -0.0393046794,  0.9995799090]
])

Bd = np.array([
    [0.0563917634],
    [0.0000018771],
    [0.0023458866]
])

Cd = np.array([[0.0, 9.0, 0.0]])

# ====================================================
# 2. CÁLCULO DO CONTROLADOR LQR + INTEGRAL (SUAVIZADO)
# ====================================================
A_aug = np.block([
    [Ad, np.zeros((3, 1))],
    [-Ts * Cd, np.eye(1)]
])

B_aug = np.block([
    [Bd],
    [np.zeros((1, 1))]
])

# ALTERAÇÃO 1: Reduzimos a punição do erro integral (era 500, agora é 50)
Q = np.diag([1.0, 10.0, 1.0, 75.0]) 

# ALTERAÇÃO 2: Aumentamos o custo da energia para frear o PWM (era 1, agora é 100)
R = np.array([[250.0]])

K_aug, S, E_ctrl = ct.dlqr(A_aug, B_aug, Q, R)

K1, K2, K3 = K_aug[0, 0:3]
Ki = -K_aug[0, 3] 

# ====================================================
# 3. CÁLCULO DO OBSERVADOR PARA DINÂMICA DE 100ms (FILTRO DE RUÍDO)
# ====================================================
# Tempo de acomodação desejado: ts = 100ms (0.1s)
# sigma = -4 / 0.1 = -40 rad/s
# z = exp(-40 * 0.01) = exp(-0.4) ~= 0.67

# ALTERAÇÃO 3: Polos mais lentos para não copiar o ruído do sensor para o motor
polos_obs_z = [0.8, 0.83, 0.79]

Ld_T = ct.place(Ad.T, Cd.T, polos_obs_z)
Ld = Ld_T.T

# ====================================================
# 4. GERAÇÃO DO CÓDIGO
# ====================================================
print("/* ============================================== */")
print("/* COPIE E COLE ESTES VALORES NO SEU control_task.c */")
print("/* ============================================== */\n")

print("// Ganhos do LQR (Pesos Q=[1, 10, 1, 50], R=100)")
print(f"static const float K1 = {K1:.7f}f;")
print(f"static const float K2 = {K2:.7f}f;")
print(f"static const float K3 = {K3:.7f}f;")
print(f"static const float Ki = {Ki:.7f}f;\n")

print("// Ganhos do Observador (Dinâmica ts ~= 100ms para filtrar ruído)")
print(f"static const float Ld1 = {Ld[0,0]:.8f}f;")
print(f"static const float Ld2 = {Ld[1,0]:.8f}f;")
print(f"static const float Ld3 = {Ld[2,0]:.8f}f;\n")