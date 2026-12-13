/*
 ============================================================
 TCC - AUTOMATIZAÇÃO DE TRANSMISSÃO MECÂNICA
 Teste inicial com PWM

 Motor A + Motor B:
 - trabalham simultaneamente
 - dividem o esforço
 - giram eletricamente em sentidos opostos

 Motor Rotação:
 - realiza o movimento rotacional do eixo

 PWM aplicado diretamente aos pinos IN do L298N.
 ENA/ENB permanecem habilitados pelos jumpers.
 ============================================================
*/

// ============================================================
// BIBLIOTECAS
// ============================================================

#include <Arduino.h>
#include <CAN.h>
#include <Preferences.h>
#include "Acionamento_CAN.h"
#include <WiFi.h>
#include <ESP32httpUpdate.h>
#include <StringUtils.h>

// ============================================================
// POTENCIÔMETROS
// ============================================================

const int POT_ROTACAO = 4;
const int POT_A       = 2;
const int POT_B       = 15;


// ============================================================
// L298N 1
// MOTORES A E B
// ============================================================

// Motor A
const int MOTOR_A_IN1 = 32;
const int MOTOR_A_IN2 = 33;

// Motor B
const int MOTOR_B_IN1 = 25;
const int MOTOR_B_IN2 = 26;


// ============================================================
// L298N 2
// MOTOR DE ROTAÇÃO
// ============================================================

const int MOTOR_ROT_IN1 = 27;
const int MOTOR_ROT_IN2 = 14;


// Segundo canal da ponte H não utilizado
const int RESERVA_IN3 = 12;
const int RESERVA_IN4 = 13;


// ============================================================
// CANAIS PWM DO ESP32
// ============================================================

// Motor A
const int CANAL_A_IN1 = 0;
const int CANAL_A_IN2 = 1;

// Motor B
const int CANAL_B_IN1 = 2;
const int CANAL_B_IN2 = 3;

// Motor de rotação
const int CANAL_ROT_IN1 = 4;
const int CANAL_ROT_IN2 = 5;


// ============================================================
// CONFIGURAÇÃO PWM
// ============================================================

const int FREQUENCIA_PWM = 5000;   // 5 kHz
const int RESOLUCAO_PWM  = 8;      // 8 bits

// PWM varia de 0 até 255
int pwmTeste = 120;

// Limites
const int PWM_MINIMO = 0;
const int PWM_MAXIMO = 255;

// Passo ao pressionar + ou -
const int PASSO_PWM = 10;


// ============================================================
// TEMPOS
// ============================================================

// Tempo de movimento em cada comando
const unsigned long TEMPO_MOVIMENTO = 500;

// Incremento da rampa
const int PASSO_RAMPA = 5;

// Tempo entre incrementos
const int TEMPO_RAMPA = 5;


// ============================================================
// PARAR MOTOR A
// ============================================================

void pararMotorA()
{
  ledcWrite(CANAL_A_IN1, 0);
  ledcWrite(CANAL_A_IN2, 0);
}


// ============================================================
// PARAR MOTOR B
// ============================================================

void pararMotorB()
{
  ledcWrite(CANAL_B_IN1, 0);
  ledcWrite(CANAL_B_IN2, 0);
}


// ============================================================
// PARAR MOTOR DE ROTAÇÃO
// ============================================================

void pararMotorRotacao()
{
  ledcWrite(CANAL_ROT_IN1, 0);
  ledcWrite(CANAL_ROT_IN2, 0);
}


// ============================================================
// PARAR TODOS
// ============================================================

void pararTodos()
{
  pararMotorA();
  pararMotorB();
  pararMotorRotacao();

  digitalWrite(RESERVA_IN3, LOW);
  digitalWrite(RESERVA_IN4, LOW);
}


// ============================================================
// MOTORES A + B
// SENTIDO 1
// ============================================================

void conjuntoSentido1(int velocidade)
{
  velocidade = constrain(velocidade, 0, 255);


  // ----------------------------------------------------------
  // MOTOR A
  //
  // IN1 = PWM
  // IN2 = LOW
  // ----------------------------------------------------------

  ledcWrite(CANAL_A_IN1, velocidade);
  ledcWrite(CANAL_A_IN2, 0);


  // ----------------------------------------------------------
  // MOTOR B
  //
  // Sentido elétrico contrário ao Motor A
  //
  // IN3 = LOW
  // IN4 = PWM
  // ----------------------------------------------------------

  ledcWrite(CANAL_B_IN1, 0);
  ledcWrite(CANAL_B_IN2, velocidade);
}


// ============================================================
// MOTORES A + B
// SENTIDO 2
// ============================================================

void conjuntoSentido2(int velocidade)
{
  velocidade = constrain(velocidade, 0, 255);


  // ----------------------------------------------------------
  // MOTOR A
  //
  // IN1 = LOW
  // IN2 = PWM
  // ----------------------------------------------------------

  ledcWrite(CANAL_A_IN1, 0);
  ledcWrite(CANAL_A_IN2, velocidade);


  // ----------------------------------------------------------
  // MOTOR B
  //
  // Sentido contrário ao Motor A
  //
  // IN3 = PWM
  // IN4 = LOW
  // ----------------------------------------------------------

  ledcWrite(CANAL_B_IN1, velocidade);
  ledcWrite(CANAL_B_IN2, 0);
}


// ============================================================
// MOTOR DE ROTAÇÃO
// SENTIDO 1
// ============================================================

void rotacaoSentido1(int velocidade)
{
  velocidade = constrain(velocidade, 0, 255);

  ledcWrite(CANAL_ROT_IN1, velocidade);
  ledcWrite(CANAL_ROT_IN2, 0);
}


// ============================================================
// MOTOR DE ROTAÇÃO
// SENTIDO 2
// ============================================================

void rotacaoSentido2(int velocidade)
{
  velocidade = constrain(velocidade, 0, 255);

  ledcWrite(CANAL_ROT_IN1, 0);
  ledcWrite(CANAL_ROT_IN2, velocidade);
}


// ============================================================
// LEITURA DOS POTENCIÔMETROS
// ============================================================

void lerPotenciometros()
{
  int posRotacao = analogRead(POT_ROTACAO);
  int posA       = analogRead(POT_A);
  int posB       = analogRead(POT_B);


  Serial.println();

  Serial.println("--------------------------------------");

  Serial.print("Pot ROTACAO: ");
  Serial.println(posRotacao);

  Serial.print("Pot MOTOR A: ");
  Serial.println(posA);

  Serial.print("Pot MOTOR B: ");
  Serial.println(posB);

  Serial.println("--------------------------------------");
}


// ============================================================
// MOSTRAR PWM
// ============================================================

void mostrarPWM()
{
  float porcentagem;

  porcentagem = (pwmTeste / 255.0) * 100.0;

  Serial.println();

  Serial.print("PWM atual: ");
  Serial.print(pwmTeste);

  Serial.print(" / 255 = ");

  Serial.print(porcentagem, 1);

  Serial.println("%");
}


// ============================================================
// TESTE MOTORES A+B
// SENTIDO 1
// ============================================================

void testarConjuntoSentido1()
{
  Serial.println();
  Serial.println("======================================");
  Serial.println("MOTORES A+B -> SENTIDO 1");
  Serial.println("======================================");

  mostrarPWM();

  Serial.println();
  Serial.println("Posicao antes:");

  lerPotenciometros();


  // ----------------------------------------------------------
  // RAMPA DE ACELERAÇÃO
  // ----------------------------------------------------------

  for (int valor = 0; valor <= pwmTeste; valor += PASSO_RAMPA)
  {
    conjuntoSentido1(valor);

    delay(TEMPO_RAMPA);
  }


  // Garante PWM final exato
  conjuntoSentido1(pwmTeste);


  // Movimento
  delay(TEMPO_MOVIMENTO);


  // Para
  pararTodos();


  delay(300);


  Serial.println();
  Serial.println("Posicao depois:");

  lerPotenciometros();
}


// ============================================================
// TESTE MOTORES A+B
// SENTIDO 2
// ============================================================

void testarConjuntoSentido2()
{
  Serial.println();
  Serial.println("======================================");
  Serial.println("MOTORES A+B -> SENTIDO 2");
  Serial.println("======================================");

  mostrarPWM();

  Serial.println();
  Serial.println("Posicao antes:");

  lerPotenciometros();


  // ----------------------------------------------------------
  // RAMPA DE ACELERAÇÃO
  // ----------------------------------------------------------

  for (int valor = 0; valor <= pwmTeste; valor += PASSO_RAMPA)
  {
    conjuntoSentido2(valor);

    delay(TEMPO_RAMPA);
  }


  conjuntoSentido2(pwmTeste);


  delay(TEMPO_MOVIMENTO);


  pararTodos();


  delay(300);


  Serial.println();
  Serial.println("Posicao depois:");

  lerPotenciometros();
}


// ============================================================
// TESTE MOTOR DE ROTAÇÃO
// SENTIDO 1
// ============================================================

void testarRotacaoSentido1()
{
  Serial.println();
  Serial.println("======================================");
  Serial.println("MOTOR ROTACAO -> SENTIDO 1");
  Serial.println("======================================");

  mostrarPWM();

  Serial.println();
  Serial.println("Posicao antes:");

  lerPotenciometros();


  // ----------------------------------------------------------
  // RAMPA
  // ----------------------------------------------------------

  for (int valor = 0; valor <= pwmTeste; valor += PASSO_RAMPA)
  {
    rotacaoSentido1(valor);

    delay(TEMPO_RAMPA);
  }


  rotacaoSentido1(pwmTeste);


  delay(TEMPO_MOVIMENTO);


  pararTodos();


  delay(300);


  Serial.println();
  Serial.println("Posicao depois:");

  lerPotenciometros();
}


// ============================================================
// TESTE MOTOR DE ROTAÇÃO
// SENTIDO 2
// ============================================================

void testarRotacaoSentido2()
{
  Serial.println();
  Serial.println("======================================");
  Serial.println("MOTOR ROTACAO -> SENTIDO 2");
  Serial.println("======================================");

  mostrarPWM();

  Serial.println();
  Serial.println("Posicao antes:");

  lerPotenciometros();


  // ----------------------------------------------------------
  // RAMPA
  // ----------------------------------------------------------

  for (int valor = 0; valor <= pwmTeste; valor += PASSO_RAMPA)
  {
    rotacaoSentido2(valor);

    delay(TEMPO_RAMPA);
  }


  rotacaoSentido2(pwmTeste);


  delay(TEMPO_MOVIMENTO);


  pararTodos();


  delay(300);


  Serial.println();
  Serial.println("Posicao depois:");

  lerPotenciometros();
}


// ============================================================
// MENU
// ============================================================

void mostrarMenu()
{
  Serial.println();
  Serial.println("======================================");
  Serial.println("     CONTROLE DOS MOTORES - TCC");
  Serial.println("======================================");

  Serial.println();

  Serial.println("1 -> Motores A+B / Sentido 1");
  Serial.println("2 -> Motores A+B / Sentido 2");

  Serial.println();

  Serial.println("3 -> Motor Rotacao / Sentido 1");
  Serial.println("4 -> Motor Rotacao / Sentido 2");

  Serial.println();

  Serial.println("5 -> Ler potenciometros");

  Serial.println();

  Serial.println("+ -> Aumentar PWM");
  Serial.println("- -> Diminuir PWM");

  Serial.println();

  Serial.println("0 -> PARAR TODOS");

  Serial.println();

  mostrarPWM();
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  // ----------------------------------------------------------
  // SERIAL
  // ----------------------------------------------------------

  Serial.begin(115200);

  delay(1000);


  // ----------------------------------------------------------
  // ADC
  // ----------------------------------------------------------

  analogReadResolution(12);


  // ----------------------------------------------------------
  // PINOS NÃO UTILIZADOS DA SEGUNDA PONTE
  // ----------------------------------------------------------

  pinMode(RESERVA_IN3, OUTPUT);
  pinMode(RESERVA_IN4, OUTPUT);

  digitalWrite(RESERVA_IN3, LOW);
  digitalWrite(RESERVA_IN4, LOW);


  // ==========================================================
  // CONFIGURAÇÃO PWM
  // ESP32 ARDUINO CORE 2.x
  // ==========================================================


  // ----------------------------------------------------------
  // MOTOR A - IN1
  // ----------------------------------------------------------

  ledcSetup(
    CANAL_A_IN1,
    FREQUENCIA_PWM,
    RESOLUCAO_PWM
  );

  ledcAttachPin(
    MOTOR_A_IN1,
    CANAL_A_IN1
  );


  // ----------------------------------------------------------
  // MOTOR A - IN2
  // ----------------------------------------------------------

  ledcSetup(
    CANAL_A_IN2,
    FREQUENCIA_PWM,
    RESOLUCAO_PWM
  );

  ledcAttachPin(
    MOTOR_A_IN2,
    CANAL_A_IN2
  );


  // ----------------------------------------------------------
  // MOTOR B - IN1
  // ----------------------------------------------------------

  ledcSetup(
    CANAL_B_IN1,
    FREQUENCIA_PWM,
    RESOLUCAO_PWM
  );

  ledcAttachPin(
    MOTOR_B_IN1,
    CANAL_B_IN1
  );


  // ----------------------------------------------------------
  // MOTOR B - IN2
  // ----------------------------------------------------------

  ledcSetup(
    CANAL_B_IN2,
    FREQUENCIA_PWM,
    RESOLUCAO_PWM
  );

  ledcAttachPin(
    MOTOR_B_IN2,
    CANAL_B_IN2
  );


  // ----------------------------------------------------------
  // MOTOR ROTAÇÃO - IN1
  // ----------------------------------------------------------

  ledcSetup(
    CANAL_ROT_IN1,
    FREQUENCIA_PWM,
    RESOLUCAO_PWM
  );

  ledcAttachPin(
    MOTOR_ROT_IN1,
    CANAL_ROT_IN1
  );


  // ----------------------------------------------------------
  // MOTOR ROTAÇÃO - IN2
  // ----------------------------------------------------------

  ledcSetup(
    CANAL_ROT_IN2,
    FREQUENCIA_PWM,
    RESOLUCAO_PWM
  );

  ledcAttachPin(
    MOTOR_ROT_IN2,
    CANAL_ROT_IN2
  );


  // ----------------------------------------------------------
  // SEGURANÇA
  // ----------------------------------------------------------

  pararTodos();


  // ----------------------------------------------------------
  // MENU
  // ----------------------------------------------------------

  mostrarMenu();
}


// ============================================================
// LOOP PRINCIPAL
// ============================================================

void loop()
{
  if (Serial.available() > 0)
  {
    char comando = Serial.read();


    switch (comando)
    {

      // ======================================================
      // MOTORES A+B - SENTIDO 1
      // ======================================================

      case '1':

        testarConjuntoSentido1();

        break;


      // ======================================================
      // MOTORES A+B - SENTIDO 2
      // ======================================================

      case '2':

        testarConjuntoSentido2();

        break;


      // ======================================================
      // MOTOR ROTAÇÃO - SENTIDO 1
      // ======================================================

      case '3':

        testarRotacaoSentido1();

        break;


      // ======================================================
      // MOTOR ROTAÇÃO - SENTIDO 2
      // ======================================================

      case '4':

        testarRotacaoSentido2();

        break;


      // ======================================================
      // POTENCIÔMETROS
      // ======================================================

      case '5':

        lerPotenciometros();

        break;


      // ======================================================
      // AUMENTAR PWM
      // ======================================================

      case '+':

        pwmTeste = pwmTeste + PASSO_PWM;

        if (pwmTeste > PWM_MAXIMO)
        {
          pwmTeste = PWM_MAXIMO;
        }

        mostrarPWM();

        break;


      // ======================================================
      // DIMINUIR PWM
      // ======================================================

      case '-':

        pwmTeste = pwmTeste - PASSO_PWM;

        if (pwmTeste < PWM_MINIMO)
        {
          pwmTeste = PWM_MINIMO;
        }

        mostrarPWM();

        break;


      // ======================================================
      // PARADA
      // ======================================================

      case '0':

        pararTodos();

        Serial.println();
        Serial.println("TODOS OS MOTORES PARADOS!");

        break;
    }
  }
}