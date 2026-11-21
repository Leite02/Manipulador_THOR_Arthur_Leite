# cinematica_direta.py
import numpy as np
from dh import calcular_matriz_dh
from parametros import NUM_JUNTAS, dh_params, OFFSETS_FISICO_DH

def vetor_juntas(valores):
    """Exige um vetor de seis números finitos. Não verifica limites."""
    try:
        vetor = np.asarray(valores, dtype=float)
    except (TypeError, ValueError) as erro:
        raise ValueError("Informe seis valores numéricos.") from erro

    if vetor.shape != (NUM_JUNTAS,):
        raise ValueError(
            f"Informe exatamente {NUM_JUNTAS} valores."
        )

    if not np.all(np.isfinite(vetor)):
        raise ValueError("NaN e infinito não são permitidos.")

    return vetor.copy()

def converter_fisico_para_dh(thetas_fisicos_deg):
    """Ângulos físicos em graus -> ângulos DH/simulador em graus."""
    return vetor_juntas(thetas_fisicos_deg) + OFFSETS_FISICO_DH

def converter_dh_para_fisico(thetas_dh_deg):
    """Ângulos DH/simulador em graus -> ângulos físicos em graus."""
    return vetor_juntas(thetas_dh_deg) - OFFSETS_FISICO_DH

def calcular_fk_dh(thetas_dh_deg):
    """Retorna a transformação do TCP em relação ao referencial 0."""
    angulos = vetor_juntas(thetas_dh_deg)
    T = np.eye(4)

    for angulo, parametros_dh in zip(angulos, dh_params):
        d, theta_offset, a, alpha = parametros_dh
        theta = np.deg2rad(angulo + theta_offset)

        T = T @ calcular_matriz_dh(d, theta, a, alpha)
    return T

def calcular_fk_fisico(thetas_fisicos_deg):
    """Recebe ângulos físicos em graus e retorna a FK."""
    return calcular_fk_dh(
        converter_fisico_para_dh(thetas_fisicos_deg)
    )
