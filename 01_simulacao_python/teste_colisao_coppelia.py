# teste_colisoes_coppelia.py
import numpy as np
from cinematica_direta import (converter_fisico_para_dh,calcular_fk_dh,calcular_fk_fisico,)
from parametros import (TEMPO_OBSERVACAO_TESTE_S,TOLERANCIA_FK_M,)
from robot_utils import (sessao_simulacao,enviar_alvos_rad,ler_posicoes_rad,verificar_colisoes,aguardar_chegada,avancar_por_tempo)
from validador import validar_limites_fisicos

# Nome, ângulos físicos em graus, deve passar pelos limites.
CONFIGURACOES_TESTE = [
    ("Zero físico / em pé",
     [0, 0, 0, 0, 0, 0], True),
    ("Configuração inclinada",
     [0, 45, -45, 0, 0, 0], True),
    ("J2 próxima do limite positivo",
     [0, 87, 0, 0, 0, 0], True),
    ("Configuração avulsa",
     [0, 50, 70, 60, 50, 0], True),
    ("Rejeição por limite negativo de J2",
     [0, -150, 0, 0, 0, 0], False),
    ("Rejeição por limite positivo de J3",
     [0, 0, 130, 0, 0, 0], False),
    ("Candidata a colisão com a base",
     [0, -77, -90, 0, -83, 0], True),
    ("Candidata a colisão do efetuador",
     [0, -80, -85, 0, -85, 0], True),
    ("Candidata a aproximação entre elos",
     [0, 0, -85, 0, 0, 0], True),
    ("Candidata a colisão com o chão",
     [0, 85, 85, 0, 0, 0], True),
]

def relatar_fk(sim, juntas, shapes, tcp, angulos_fisicos):
    """
    Separa:
    - erro geométrico usando ângulos medidos;
    - diferença em relação ao alvo solicitado.
    """
    q_medido_dh = np.rad2deg(ler_posicoes_rad(sim, juntas))
    pos_fk_medida = calcular_fk_dh(q_medido_dh)[:3, 3]
    pos_fk_alvo = calcular_fk_fisico(angulos_fisicos)[:3, 3]
    pos_tcp = np.asarray(
        sim.getObjectPosition(tcp, shapes["Base"]),
        dtype=float,
    )

    erro_modelo = np.linalg.norm(pos_fk_medida - pos_tcp)
    erro_alvo = np.linalg.norm(pos_fk_alvo - pos_tcp)

    print("\n[FK] Comparação no referencial da base:")
    print("   FK com juntas medidas:", np.round(pos_fk_medida, 5))
    print("   TCP no CoppeliaSim:   ", np.round(pos_tcp, 5))
    print("   FK do alvo solicitado:", np.round(pos_fk_alvo, 5))
    print(f"   Erro de posição do modelo: {erro_modelo:.6f} m")
    print(f"   Distância ao TCP do alvo:  {erro_alvo:.6f} m")

    if erro_modelo <= TOLERANCIA_FK_M:
        print("   [OK] Erro de posição dentro da tolerância.")
    else:
        print("   [REVISAR] Erro de posição acima da tolerância.")



def executar_testes_completos():
    print("=" * 70)
    print("TESTES DE LIMITES, POSIÇÃO DO TCP E COLISÕES")
    print("Os movimentos NÃO serão bloqueados por colisão ou altura.")
    print("Pressione Enter antes de cada caso ou q para encerrar.")
    print("=" * 70)

    try:
        with sessao_simulacao() as (_, sim, juntas, shapes, tcp):
            total = len(CONFIGURACOES_TESTE)
            for indice, caso in enumerate(CONFIGURACOES_TESTE, start=1):
                nome, angulos_fisicos, limites_esperados = caso

                print(f"\n{'=' * 70}")
                print(f"[TESTE {indice}/{total}] {nome}")
                print("Ângulos físicos:", angulos_fisicos)

                entrada = input("Enter para executar / q para sair: ")
                if entrada.strip().lower() == "q":
                    break

                limites_ok = validar_limites_fisicos(angulos_fisicos)

                if limites_ok != limites_esperados:
                    raise RuntimeError(
                        "Resultado de limites diferente do esperado."
                    )

                if not limites_ok:
                    print("[OK] Rejeição por limite confirmada.")
                    continue

                destino_dh = converter_fisico_para_dh(angulos_fisicos)
                destino_rad = np.deg2rad(destino_dh)
                colisoes_observadas = set()

                def observar_colisoes():
                    atuais = verificar_colisoes(sim, shapes)
                    for par in atuais:
                        if par not in colisoes_observadas:
                            print(
                                f"   [COLISÃO OBSERVADA] "
                                f"{par[0]} x {par[1]}"
                            )
                            colisoes_observadas.add(par)

                # Registra também colisões presentes antes do comando.
                print("[INÍCIO] Consultando a configuração atual.")
                observar_colisoes()

                print("[AÇÃO] Enviando alvo diretamente aos motores.")
                enviar_alvos_rad(sim, juntas, destino_rad)

                chegou, erros = aguardar_chegada(
                    sim,
                    juntas,
                    destino_rad,
                    observar=observar_colisoes,
                )

                if chegou:
                    print("[OK] Alvo atingido dentro da tolerância.")
                else:
                    print("[AVISO] O alvo não foi atingido no prazo.")
                    print("Erros por junta, em graus:", np.round(erros, 3))

                # Mantém a observação por um curto período adicional.
                avancar_por_tempo(
                    sim,
                    TEMPO_OBSERVACAO_TESTE_S,
                    observar=observar_colisoes,
                )

                relatar_fk(sim, juntas, shapes, tcp, angulos_fisicos)

                colisoes_finais = verificar_colisoes(sim, shapes)

                print("\n[RESUMO DE COLISÕES]")
                if colisoes_observadas:
                    print("   Pares observados no início/percurso/espera:")
                    for nome1, nome2 in sorted(colisoes_observadas):
                        print(f"   - {nome1} x {nome2}")
                else:
                    print("   Nenhuma colisão detectada nas consultas.")

                if colisoes_finais:
                    print("   Presentes na configuração final:")
                    for nome1, nome2 in colisoes_finais:
                        print(f"   - {nome1} x {nome2}")
                else:
                    print("   Nenhuma colisão na configuração final.")

                enviar_alvos_rad(
                    sim, juntas, ler_posicoes_rad(sim, juntas)
                )

    except (KeyboardInterrupt, EOFError):
        print("\n[INFO] Encerramento solicitado.")
    except Exception as erro:
        print(f"\n[ERRO] Testes interrompidos: {erro}")
    finally:
        print("[INFO] Programa de testes encerrado.")

if __name__ == "__main__":
    executar_testes_completos()
