#!/usr/bin/env pybricks-micropython
from pybricks.ev3devices import Motor, ColorSensor #pyright: ignore[reportMissingImports]
from pybricks.parameters import Port, Button #pyright: ignore[reportMissingImports]
from pybricks.tools import wait, StopWatch #pyright: ignore[reportMissingImports]
from pybricks.hubs import EV3Brick #pyright: ignore[reportMissingImports]
from pybricks.media.ev3dev import Font #pyright: ignore[reportMissingImports]

ev3 = EV3Brick()
ev3.screen.clear()
try:
    ev3.screen.set_font(Font(size=14, bold=True))
except Exception:
    pass

#variaveis dos componentes
motor_esquerda = Motor(Port.A)
motor_direita = Motor(Port.B)
sensor_esquerda = ColorSensor(Port.S2)
sensor_direita = ColorSensor(Port.S1)

#parametros de velocidade e controle
velocidade_base = 100 #potencia base (%) ajustavel no menu

#parametros do PID (kp, ki, kd)
kp = 1.30
ki = 0.01
kd = 0.65
limite_integral = 100.0 #anti-windup da integral

#parametros de leitura da pista
limiar_preto = 10 #reflexao <= limiar_preto conta como preto
tempo_cruzamento_ms = 350 #tempo maximo ignorando o PID no cruzamento
periodo_loop_ms = 3 #periodo do loop de controle
mascara_botao = 31 #checa o botao a cada 32 loops

#parametros do menu
modo_pid = 0
modo_velocidade = 1
passo_ganho = 0.05 #passo do kp e do kd
passo_velocidade = 5
velocidade_maxima = 90
velocidade_minima = 15
tempo_segurar_ms = 500 #tempo segurando o botao central para trocar de modo
atraso_botao_ms = 180 #evita repeticao rapida ao segurar o botao


#-------------------- interface --------------------

def desenhar_tela(modo):
    ev3.screen.clear()
    ev3.screen.draw_text(4, 4, "=== PID EV3 ===")

    seta_kp = ">" if modo == modo_pid else " "
    seta_kd = ">" if modo == modo_pid else " "
    seta_vel = ">" if modo == modo_velocidade else " "

    ev3.screen.draw_text(4, 26, "{}KP: {:.2f} (Cim/Bai)".format(seta_kp, kp))
    ev3.screen.draw_text(4, 46, "{}KD: {:.2f} (Dir/Esq)".format(seta_kd, kd))
    ev3.screen.draw_text(4, 66, "{}VEL: {}%".format(seta_vel, velocidade_base))

    if modo == modo_pid:
        ev3.screen.draw_text(4, 90, "[MEIO] Largar/Parar")
        ev3.screen.draw_text(4, 108, "[SEG.MEIO] Mudar VEL")
    else:
        ev3.screen.draw_text(4, 90, "Cim/Bai: VEL +-5")
        ev3.screen.draw_text(4, 108, "[MEIO] Voltar PID")

def esperar_soltar():
    while ev3.buttons.pressed():
        wait(20)
    wait(50)

def parar_motores():
    motor_esquerda.brake()
    motor_direita.brake()


#-------------------- seguidor de linha --------------------

#obs: o loop principal fica inline de proposito (sem chamar funcoes por ciclo)
#para manter o periodo de ~3 ms
def seguir_linha(v_base, kp, kd, ki, preto, cruz_ms):
    #aliases locais para leitura mais rapida dentro do loop
    ler_esq = sensor_esquerda.reflection
    ler_dir = sensor_direita.reflection
    dc_esq = motor_esquerda.dc
    dc_dir = motor_direita.dc
    ler_botoes = ev3.buttons.pressed
    botao_central = Button.CENTER
    relogio = StopWatch()
    tempo = relogio.time

    lim_integral = limite_integral
    periodo = periodo_loop_ms
    mascara = mascara_botao

    #estado do controle
    erro_anterior = ler_esq() - ler_dir()
    integral = 0.0
    derivada = 0.0

    #estado do cruzamento (os dois sensores no preto)
    em_cruzamento = False
    t_cruzamento = 0

    #cache dos ultimos comandos enviados aos motores (evita reenviar o mesmo valor)
    ultimo_esq = 999
    ultimo_dir = 999

    loops = 0
    t_proximo = tempo()

    try:
        while True:
            #espera o proximo ciclo
            agora = tempo()
            if agora < t_proximo:
                if t_proximo - agora > 1:
                    wait(1)
                continue
            t_proximo = agora + periodo

            #botao central encerra o seguidor
            if (loops & mascara) == 0 and botao_central in ler_botoes():
                break

            #leitura dos sensores
            le = ler_esq()
            ld = ler_dir()

            #calculo do erro
            if le <= preto and ld <= preto:
                #cruzamento: ambos no preto, ignora o PID
                em_cruzamento = True
                t_cruzamento = agora
                erro = 0
                derivada = 0.0
                integral = 0.0
                erro_anterior = 0

            elif em_cruzamento:
                if (le > preto and ld > preto) or (agora - t_cruzamento > cruz_ms):
                    #saiu do cruzamento (ou estourou o tempo), retoma o PID
                    em_cruzamento = False
                    erro = le - ld
                    derivada = 0.0
                    integral = 0.0
                    erro_anterior = erro
                else:
                    #ainda cruzando
                    erro = 0
                    derivada = 0.0
                    integral = 0.0
                    erro_anterior = 0

            else:
                #seguindo a linha normalmente
                erro = le - ld
                derivada = erro - erro_anterior
                erro_anterior = erro
                if ki != 0.0:
                    integral += erro
                    if integral > lim_integral:
                        integral = lim_integral
                    elif integral < -lim_integral:
                        integral = -lim_integral

            #formula do PID
            correcao = kp * erro + kd * derivada + ki * integral
            potencia_esq = v_base + correcao
            potencia_dir = v_base - correcao

            #redistribui o excedente quando um motor passa de 100%
            if potencia_esq > 100.0:
                potencia_dir -= potencia_esq - 100.0
                potencia_esq = 100.0
            elif potencia_dir > 100.0:
                potencia_esq -= potencia_dir - 100.0
                potencia_dir = 100.0

            #limita as potencias entre -100 e 100
            if potencia_esq > 100.0:
                potencia_esq = 100.0
            elif potencia_esq < -100.0:
                potencia_esq = -100.0
            if potencia_dir > 100.0:
                potencia_dir = 100.0
            elif potencia_dir < -100.0:
                potencia_dir = -100.0

            esq_int = int(potencia_esq)
            dir_int = int(potencia_dir * 0.93)

            #so envia ao motor se o valor mudou
            if esq_int != ultimo_esq:
                dc_esq(esq_int)
                ultimo_esq = esq_int
            if dir_int != ultimo_dir:
                dc_dir(dir_int)
                ultimo_dir = dir_int

            loops += 1
    finally:
        parar_motores()


#-------------------- menu --------------------

def processar_modo_pid(botoes):
    global kp, kd, modo

    if Button.UP in botoes:
        kp = round(kp + passo_ganho, 2)
        ev3.speaker.beep(1000, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.DOWN in botoes:
        kp = max(0.0, round(kp - passo_ganho, 2))
        ev3.speaker.beep(700, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.RIGHT in botoes:
        kd = round(kd + passo_ganho, 2)
        ev3.speaker.beep(1100, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.LEFT in botoes:
        kd = max(0.0, round(kd - passo_ganho, 2))
        ev3.speaker.beep(600, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.CENTER in botoes:
        #segurar = muda para o modo de velocidade, clique curto = larga o robo
        cronometro_botao = StopWatch()
        while Button.CENTER in ev3.buttons.pressed():
            if cronometro_botao.time() >= tempo_segurar_ms:
                modo = modo_velocidade
                ev3.speaker.beep(900, 60)
                desenhar_tela(modo)
                esperar_soltar()
                break
            wait(20)

        if modo == modo_pid:
            ev3.speaker.beep(1400, 60)
            wait(300)
            seguir_linha(velocidade_base, kp, kd, ki, limiar_preto, tempo_cruzamento_ms)
            ev3.speaker.beep(500, 80)
            esperar_soltar()
            desenhar_tela(modo)

def processar_modo_velocidade(botoes):
    global velocidade_base, modo

    if Button.UP in botoes:
        velocidade_base = min(velocidade_maxima, velocidade_base + passo_velocidade)
        ev3.speaker.beep(1200, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.DOWN in botoes:
        velocidade_base = max(velocidade_minima, velocidade_base - passo_velocidade)
        ev3.speaker.beep(600, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.CENTER in botoes:
        esperar_soltar()
        modo = modo_pid
        ev3.speaker.beep(900, 40)
        desenhar_tela(modo)


#-------------------- programa principal --------------------

modo = modo_pid
desenhar_tela(modo)

try:
    while True:
        botoes = ev3.buttons.pressed()

        if modo == modo_pid:
            processar_modo_pid(botoes)
        else:
            processar_modo_velocidade(botoes)

        wait(20)
finally:
    parar_motores()
