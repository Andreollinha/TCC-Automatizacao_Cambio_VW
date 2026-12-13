// ================================================================
// TCC - CAMBIO VW 014 | CONTROLE RECONSTRUIDO DO ZERO
// ESP32 (Arduino core 2.x / PlatformIO), 3 motores CC e L298N
// Controle PI digital a 1 ms. Comandos: C, M, D, 1, 2, 3, 4, R, N, P, 0
// REV2: quatro posicoes, inversao vertical, rotacao sustentada e telemetria 100 Hz.
// ADICOES: faixa de engate estavel e D por faixas de velocidade.
// AJUSTE 2026-11-03: confirmacao do neutro por media e margem coerente.
// Calibracao axial: inicio no batente inferior. Rotacao: estabilidade por medias.
// Confirmacao axial por curso relevante e estabilidade em janela de amostras.
// A estabilidade so indica posicao compativel com engate; nao substitui sensor de marcha.
// ================================================================
#include <Arduino.h>
#include <math.h>

// ---------------------- LIGACOES -------------------------------
#define PWM_Motor_A       13
#define Motor_A_IN1       12
#define Motor_A_IN2       14
#define PWM_Motor_B       25
#define Motor_B_IN1       26
#define Motor_B_IN2       27
#define PWM_Motor_Rotacao 17
#define Motor_Rotacao_IN1 5
#define Motor_Rotacao_IN2 18
#define Potenciometro_Rotacao 2
#define Potenciometro_Motor_A  4
#define Potenciometro_Motor_B  15
#define Canal_Motor_A 0
#define Canal_Motor_B 1
#define Canal_Rotacao  2

// ---------------------- AJUSTES --------------------------------
// Ganhos em PWM/contagem ADC (NAO em V/rad do modelo MATLAB).
// Sao os mesmos valores numericos do PI original, aplicados a uma
// escala de comando pratica para o mecanismo real.
float Kp = 12.783f;
float Ki = 0.44745f;

const uint32_t Periodo_Controle_us = 1000; // 1 kHz nominal
const uint32_t Frequencia_PWM = 10000;
const int PWM_Maximo = 255;
const int PWM_Minimo_Movimento = 240;
const int PWM_Calibracao = 255;
const int PWM_Referencia = 255;

// Alvos de cada corredor (fracao do curso rotacional calibrado).
float Fracao_Rotacao_12 = 0.75f; // 75% do curso MEDIDO, para calibrar e selecionar 1/2
float Fracao_Rotacao_Re = 1.50f; // extrapolacao original; a re NAO e calibrada nesta revisao
float Fracao_Engate_Re = 0.50f;  // mantem a direcao fisica original: neutro -> superior

const int Tolerancia_AB = 10;        // curso axial ~90 contagens
const int Tolerancia_Rotacao = 2;   // curso rotacional ~20 contagens
const int Histerese_AB = 4;
const int Histerese_Rotacao = 1;
const int Margem_Neutro = 10;
const int Margem_Seguranca_Corredor = 7;

// Ao sair da 2a ou 4a (lado INFERIOR) para uma troca que precisa rotacionar:
// A/B ultrapassam o neutro em direcao ao extremo SUPERIOR e depois
// retornam descendo ao neutro. Nao se aplica a 1a/3a nem a trocas diretas.
// Em caso de necessidade, ajuste apenas este valor apos testar em bancada.
const int Avanco_Acima_Neutro_ADC = 25;
// Posiciona o neutro 10% do CURSO TOTAL acima do valor inicialmente calculado.
// A direcao de subida e definida pelos extremos calibrados de cada motor.
const float Fracao_Neutro_Acima = 0.10f;

const uint32_t Tempo_Confirmacao_ms = 130;
const uint32_t Tempo_Maximo_Axial_ms = 5500;
const uint32_t Tempo_Maximo_Rotacao_ms = 4000;
const uint32_t Tempo_Maximo_Calibracao_ms = 4500;
const uint32_t Tempo_Sem_Progresso_ms = 1250;
const int Progresso_Minimo_ADC = 3;
const uint32_t Tempo_Diagnostico_ms = 250;

// Nem todo engate alcança o batente AXIAL medido sem carga na calibração.
// Em ensaios reais, o eixo pode estabilizar antes do extremo quando
// a marcha entra. Essa confirmação ALTERNATIVA vale só para 1/2/3/4,
// jamais para o neutro, mudança de canaleta ou ré.
// Criterio de FAIXA DE ENGATE (somente para engate axial, nunca neutro/rotacao):
// cada motor >=55%, media dos dois >=65%, ambos <=120%.
// Somente se houver estabilidade da janela e acomodacao apos desenergizar.
const float Fracao_Minima_Engate = 0.55f;
const float Fracao_Media_Engate = 0.65f;
const float Fracao_Maxima_Engate = 1.20f;
// A/B nao precisam alcancar os batentes da calibracao para aceitar a posicao.
// Analisa uma janela COMPLETA; nao reinicia estabilidade por cada pico isolado.
const uint32_t Tempo_Minimo_Engate_ms = 450;
const uint32_t Intervalo_Janela_Engate_ms = 20;
const int Amostras_Janela_Engate = 17; // aproximadamente 320 ms
const float Faixa_Janela_A_ADC = 13.0f;
const float Faixa_Janela_B_ADC = 10.0f;
const float Variacao_Medias_Engate_ADC = 4.5f;
const int Variacao_Maxima_Solta_Engate_ADC = 12; // margem para acomodacao com leitura ruidosa


// Ligacoes verificadas nos ensaios anteriores:
// Para buscar o extremo axial superior: A eletrico +, B eletrico -.
// Para rotacionar da canaleta 3/4 para 1/2: eletrico -.
// Troque SOMENTE se a montagem fisica tiver sido invertida.
const int Sentido_Subida_A = +1;
const int Sentido_Subida_B = -1;
const int Sentido_Rotacao_12 = -1;

// ------------------- MODO D / PERFIL SIMULADO -------------------
// Faixas com histerese (km/h): sobe 50/100/150; reduz 40/90/140.
// Perfil: 0 -> 210 -> 75 -> 160, com modulo de aceleracao 25 km/h/s.
// Limiar a limiar de 50 km/h: 2 s de CONDUCAO, alem do tempo da manobra.
// O tempo de conducao NAO avanca durante a troca nem a acomodacao.
const float Subida_12_kmh = 50.0f;
const float Subida_23_kmh = 100.0f;
const float Subida_34_kmh = 150.0f;
const float Reducao_21_kmh = 40.0f;
const float Reducao_32_kmh = 90.0f;
const float Reducao_43_kmh = 140.0f;
const float Intervalo_Entre_Limiares_s = 2.0f;
const float Aceleracao_D_kmh_s = (Subida_23_kmh - Subida_12_kmh) / Intervalo_Entre_Limiares_s;
const uint32_t Fim_Rampa_1_ms = (uint32_t)(210000.0f / Aceleracao_D_kmh_s + 0.5f);
const uint32_t Fim_Rampa_2_ms = Fim_Rampa_1_ms + (uint32_t)(135000.0f / Aceleracao_D_kmh_s + 0.5f);
const uint32_t Fim_Perfil_D_ms = Fim_Rampa_2_ms + (uint32_t)(85000.0f / Aceleracao_D_kmh_s + 0.5f);
const uint32_t Tempo_Desacoplamento_SIM_ms = 700;
const uint32_t Tempo_Acomodacao_D_ms = 1000;

// Embreagem SIMULADA: GPIO23 fornece sinal PWM; nao ha sensor de embreagem.
const int Pino_Embreagem_SIM = 23;
const int Canal_Embreagem_SIM = 3;
bool Modo_D = false;
bool Troca_Em_D = false;
float Velocidade_SIM_kmh = 0.0f;
float Velocidade_Referencia_kmh = 0.0f; // perfil de entrada; nao existe sensor de velocidade
uint32_t Tempo_Conducao_D_ms = 0;
uint32_t Ultimo_Tempo_D_ms = 0;
bool Perfil_D_Concluido = false;
float Posicao_Embreagem_SIM = 100.0f; // 100% = desacoplada
float Alvo_Embreagem_SIM = 100.0f;
float Integral_Embreagem_SIM = 0.0f;
float Erro_Anterior_Embreagem_SIM = 0.0f;
int PWM_Embreagem_SIM = 255;

void Atualizar_Embreagem_SIM();
void Desacoplar_Embreagem_SIM();

// ---------------------- ESTRUTURAS -----------------------------
struct Motor {
  Motor(int canal_, int pwm_, int in1_, int in2_, int adc_)
    : canal(canal_), pwmPin(pwm_), in1(in1_), in2(in2_), adcPin(adc_) {}
  int canal, pwmPin, in1, in2, adcPin;
  float pos = 0;          // ADC filtrado
  int leitura = 0;        // ADC instantaneo
  int polaridadeADC = 1;  // sinal da variacao ADC por acionamento eletrico +
  int alvo = 0;
  int tolerancia = 9;
  int histerese = 4;
  float integral = 0;
  float erroAnterior = 0;
  int comandoEletrico = 0;
  int pwmAplicado = 0;
  bool alvoValido = false; // alvo conhecido, mesmo apos desligar a malha
  bool ativo = false;
  bool chegou = false;
};

Motor Motor_A = {Canal_Motor_A, PWM_Motor_A, Motor_A_IN1, Motor_A_IN2, Potenciometro_Motor_A};
Motor Motor_B = {Canal_Motor_B, PWM_Motor_B, Motor_B_IN1, Motor_B_IN2, Potenciometro_Motor_B};
Motor Motor_Rotacao = {Canal_Rotacao, PWM_Motor_Rotacao, Motor_Rotacao_IN1, Motor_Rotacao_IN2, Potenciometro_Rotacao};

int Extremo_Inferior_A = 0, Extremo_Superior_A = 0;
int Extremo_Inferior_B = 0, Extremo_Superior_B = 0;
struct Posicao_Marcha { int a = 0, b = 0; };
Posicao_Marcha Posicoes_Marchas[5]; // indices 1..4; 1/3 superior, 2/4 inferior
int Neutro_A = 0, Neutro_B = 0;
int Rotacao_34 = 0, Rotacao_12_Maxima = 0;
int Alvo_Rotacao_12 = 0, Alvo_Rotacao_Re = 0;

bool Calibrado = false;
bool Executando = false;
bool Cancelado = false;
bool Sustentar_Rotacao_Engatada = false;
uint32_t Desvio_Sustentacao_Desde = 0, PWM_Sustentacao_Desde = 0;
char Marcha_Atual = '?';
uint32_t Ultimo_Ciclo_us = 0;
uint32_t Ultimo_Diagnostico_ms = 0;
const char *Etapa = "INATIVO";


// ---------------- TELEMETRIA: BUFFER CIRCULAR -------------------
// T2: 100 Hz nominal, independente do PI nominal de 1 kHz.
// 512 amostras (~5,12 s). Nao bloqueia o controle esperando a UART.
const uint32_t Baud_Serial = 460800;
const uint32_t Periodo_Telemetria_ms = 10;
const unsigned Capacidade_Telemetria = 512;
struct Amostra_Telemetria {
  uint32_t tempo, sequencia, perdidas, atrasadas, conducao;
  float pos[3], velocidade, referencia, embPos, embAlvo;
  int16_t alvo[3], pwm[3], bruto[3], embPWM;
  uint8_t ativos, validos, calibrado, executando, troca;
  char modo, marcha;
};
Amostra_Telemetria Buffer_Telemetria[Capacidade_Telemetria];
unsigned Inicio_Telemetria=0, Quantidade_Telemetria=0;
uint32_t Ultima_Telemetria=0, Sequencia_Telemetria=0, Perdidas_Telemetria=0;
uint32_t Atrasadas_Telemetria=0;
bool Telemetria_Habilitada=true;
void Registrar_Telemetria() {
  uint32_t agora=millis(), intervalo=agora-Ultima_Telemetria;
  if (!Telemetria_Habilitada || intervalo<Periodo_Telemetria_ms) return;
  // Conta periodos sem amostra; nao inventa amostras para preencher atrasos.
  if (Ultima_Telemetria) Atrasadas_Telemetria += intervalo/Periodo_Telemetria_ms-1;
  Ultima_Telemetria=agora;
  uint32_t seq=Sequencia_Telemetria++;
  if (Quantidade_Telemetria==Capacidade_Telemetria) {++Perdidas_Telemetria;return;}
  Amostra_Telemetria &a=Buffer_Telemetria[(Inicio_Telemetria+Quantidade_Telemetria)%Capacidade_Telemetria];
  a.tempo=agora;a.sequencia=seq;a.perdidas=Perdidas_Telemetria;a.atrasadas=Atrasadas_Telemetria;
  a.ativos=0;a.validos=0;a.calibrado=Calibrado;a.modo=Modo_D?'D':'M';a.marcha=Marcha_Atual;
  a.velocidade=Velocidade_SIM_kmh;a.referencia=Velocidade_Referencia_kmh;
  a.embPos=Posicao_Embreagem_SIM;a.embAlvo=Alvo_Embreagem_SIM;a.embPWM=PWM_Embreagem_SIM;
  a.conducao=Tempo_Conducao_D_ms;a.executando=Executando;a.troca=Troca_Em_D;
  Motor *m[]={&Motor_A,&Motor_B,&Motor_Rotacao};
  for(int i=0;i<3;++i){
    a.pos[i]=m[i]->pos;a.alvo[i]=m[i]->alvo;a.bruto[i]=m[i]->leitura;
    a.pwm[i]=m[i]->comandoEletrico*max(0,m[i]->pwmAplicado);
    if(m[i]->ativo)a.ativos|=(1<<i);
    if(m[i]->alvoValido)a.validos|=(1<<i);
  }
  ++Quantidade_Telemetria;
}
void Transmitir_Telemetria() {
  if(!Quantidade_Telemetria)return;
  const Amostra_Telemetria &a=Buffer_Telemetria[Inicio_Telemetria];
  char linha[360];
  int n=snprintf(linha,sizeof(linha),
    "T2,%lu,%lu,%lu,%c,%c,%u,%.2f,%d,%d,%u,%.2f,%d,%d,%u,%.2f,%d,%d,%u,"
    "%u,%u,%u,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%d,%lu,%u,%u,%lu\n",
    (unsigned long)a.tempo,(unsigned long)a.sequencia,(unsigned long)a.perdidas,
    a.modo,a.marcha,(unsigned)a.calibrado,
    a.pos[0],a.alvo[0],a.pwm[0],(unsigned)(a.ativos&1),
    a.pos[1],a.alvo[1],a.pwm[1],(unsigned)((a.ativos>>1)&1),
    a.pos[2],a.alvo[2],a.pwm[2],(unsigned)((a.ativos>>2)&1),
    (unsigned)(a.validos&1),(unsigned)((a.validos>>1)&1),(unsigned)((a.validos>>2)&1),
    a.bruto[0],a.bruto[1],a.bruto[2],a.velocidade,a.referencia,a.embPos,a.embAlvo,a.embPWM,
    (unsigned long)a.conducao,(unsigned)a.executando,(unsigned)a.troca,(unsigned long)a.atrasadas);
  if(n<=0 || n>=(int)sizeof(linha))return;
  if(Serial.availableForWrite()<n)return;
  Serial.write((const uint8_t*)linha,n);
  Inicio_Telemetria=(Inicio_Telemetria+1)%Capacidade_Telemetria;
  --Quantidade_Telemetria;
}

// ---------------------- FUNCOES BASICAS ------------------------
int Sinal(int valor) { return valor >= 0 ? +1 : -1; }
int Arredondar(float valor) { return (int)lroundf(valor); }

void Acionar(Motor &m, int comando, int pwm) {
  comando = comando > 0 ? 1 : (comando < 0 ? -1 : 0);
  pwm = constrain(pwm, 0, PWM_Maximo);
  if (comando == 0 || pwm == 0) { comando = 0; pwm = 0; }
  if (comando != m.comandoEletrico) {
    ledcWrite(m.canal, 0);
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, LOW);
    if (comando != 0) {
      // Breve intervalo antes de inverter a ponte H.
      delayMicroseconds(70);
      digitalWrite(m.in1, comando > 0 ? HIGH : LOW);
      digitalWrite(m.in2, comando < 0 ? HIGH : LOW);
    }
    m.comandoEletrico = comando;
    m.pwmAplicado = -1; // forca atualizar o PWM depois de mudar sentido
  }
  if (pwm != m.pwmAplicado) {
    ledcWrite(m.canal, pwm);
    m.pwmAplicado = pwm;
  }
}

void Desligar(Motor &m) {
  m.ativo = false;
  m.integral = 0;
  m.erroAnterior = 0;
  Acionar(m, 0, 0);
}
void Desligar_Axiais() {
  Desligar(Motor_A);
  Desligar(Motor_B);
}
void Parar_Motores() {
  Sustentar_Rotacao_Engatada = false;
  Desvio_Sustentacao_Desde = PWM_Sustentacao_Desde = 0;
  Desligar_Axiais();
  Desligar(Motor_Rotacao);
}

void Ler_Sensores(bool reiniciarFiltro = false) {
  Motor *motores[3] = {&Motor_A, &Motor_B, &Motor_Rotacao};
  for (int i = 0; i < 3; ++i) {
    Motor &m = *motores[i];
    m.leitura = analogRead(m.adcPin);
    // Filtragem forte na rotacao, pois seu curso util e pequeno.
    float alpha = (i == 2) ? 0.065f : 0.24f;
    if (reiniciarFiltro) m.pos = m.leitura;
    else m.pos += alpha * (m.leitura - m.pos);
  }
}

void Ler_Media_Inicial() {
  long a = 0, b = 0, r = 0;
  for (int i = 0; i < 24; ++i) {
    a += analogRead(Potenciometro_Motor_A);
    b += analogRead(Potenciometro_Motor_B);
    r += analogRead(Potenciometro_Rotacao);
    delayMicroseconds(400);
  }
  Motor_A.pos = (float)a / 24;
  Motor_B.pos = (float)b / 24;
  Motor_Rotacao.pos = (float)r / 24;
  Motor_A.leitura = Arredondar(Motor_A.pos);
  Motor_B.leitura = Arredondar(Motor_B.pos);
  Motor_Rotacao.leitura = Arredondar(Motor_Rotacao.pos);
  Ultimo_Ciclo_us = micros();
}

bool Verificar_Sensores() {
  // So sinaliza desconexao grosseira; nao bloqueia por picos moderados.
  return Motor_A.pos > 30 && Motor_A.pos < 4065 &&
         Motor_B.pos > 30 && Motor_B.pos < 4065 &&
         Motor_Rotacao.pos > 30 && Motor_Rotacao.pos < 4065;
}

bool Checar_Cancelamento() {
  Transmitir_Telemetria();
  Atualizar_Embreagem_SIM();
  while (Serial.available()) {
    char tecla = Serial.read();
    if (tecla == '0' || tecla == ' ') Cancelado = true;
    // Demais caracteres recebidos durante o movimento sao descartados.
  }
  if (Cancelado) {
    Parar_Motores();
    Marcha_Atual = '?';
    Serial.println("CANCELADO: motores desligados. Referencia de marcha indefinida.");
    return true;
  }
  return false;
}

void Mostrar_Posicao() {
  Serial.printf("Posicoes: A=%d B=%d Rot=%d | Alvos: A=%d B=%d Rot=%d | PWM=%d/%d/%d | Marcha=%c\n",
    Arredondar(Motor_A.pos), Arredondar(Motor_B.pos), Arredondar(Motor_Rotacao.pos),
    Motor_A.alvo, Motor_B.alvo, Motor_Rotacao.alvo,
    Motor_A.pwmAplicado, Motor_B.pwmAplicado, Motor_Rotacao.pwmAplicado, Marcha_Atual);
}

void Configurar_Alvo(Motor &m, int alvo, int tolerancia, int histerese) {
  m.alvo = alvo;
  m.alvoValido = true;
  m.tolerancia = tolerancia;
  m.histerese = histerese;
  m.integral = 0;
  m.erroAnterior = 0;
  m.ativo = true;
  m.chegou = false;
}

// Controle PI de posicao, integral trapezoidal (Tustin).
// Erro em contagens ADC e saida do PI em unidades PWM, de -255 a 255.
int Calcular_PWM_PI(Motor &m, float dt) {
  if (!m.ativo) return 0;
  float erro = (float)m.alvo - m.pos;
  float magnitude = fabsf(erro);
  if (magnitude <= m.tolerancia) m.chegou = true;
  else if (magnitude > m.tolerancia + m.histerese) m.chegou = false;
  if (m.chegou) {
    m.integral = 0;
    m.erroAnterior = 0;
    return 0;
  }

  float incremento = Ki * dt * (erro + m.erroAnterior) * 0.5f;
  float integralTentativa = m.integral + incremento;
  float saidaTentativa = Kp * erro + integralTentativa;
  // Anti-windup: nao acumula integral quando o comando ja satura.
  if ((fabsf(saidaTentativa) < PWM_Maximo) ||
      (saidaTentativa > PWM_Maximo && incremento < 0) ||
      (saidaTentativa < -PWM_Maximo && incremento > 0)) {
    m.integral = constrain(integralTentativa, -(float)PWM_Maximo, (float)PWM_Maximo);
  }
  m.erroAnterior = erro;
  float saida = constrain(Kp * erro + m.integral, -(float)PWM_Maximo, (float)PWM_Maximo);
  if (saida * erro <= 0) return 0;
  int pwm = Arredondar(fabsf(saida));
  // Compensa a zona morta do motor/ponte H: perto do alvo chega a
  // PWM_Minimo_Movimento e desliga ao entrar na tolerancia.
  return constrain(pwm, PWM_Minimo_Movimento, PWM_Maximo);
}

void Atualizar_Motor_PI(Motor &m, float dt) {
  if (!m.ativo) { Acionar(m, 0, 0); return; }
  int pwm = Calcular_PWM_PI(m, dt);
  int direcao = pwm == 0 ? 0 : Sinal(m.alvo - Arredondar(m.pos)) * m.polaridadeADC;
  Acionar(m, direcao, pwm);
}

// Um unico ciclo de controle, usado em todas as etapas.
void Atualizar_Controle() {
  uint32_t agora = micros();
  uint32_t intervalo = agora - Ultimo_Ciclo_us;
  if (intervalo < Periodo_Controle_us) return;
  Ultimo_Ciclo_us = agora;
  float dt = constrain(intervalo * 1e-6f, 0.0005f, 0.005f);
  Ler_Sensores();
  Atualizar_Motor_PI(Motor_A, dt);
  Atualizar_Motor_PI(Motor_B, dt);
  Atualizar_Motor_PI(Motor_Rotacao, dt);
  Registrar_Telemetria();
}

// Aguarda sem interromper o PI (quando houver motores ativos).
bool Esperar_Ativo(uint32_t duracao_ms) {
  uint32_t inicio = millis();
  uint32_t desvioDesde = 0;
  while (millis() - inicio < duracao_ms) {
    if (Checar_Cancelamento()) return false;
    Atualizar_Controle();
    if (!Verificar_Sensores()) { Parar_Motores(); return false; }
    if (Motor_Rotacao.ativo && fabsf(Motor_Rotacao.pos - Motor_Rotacao.alvo) > Margem_Seguranca_Corredor) {
      if (!desvioDesde) desvioDesde = millis();
      if (millis() - desvioDesde > 400) {
        Serial.println("FALHA: rotacao nao mantida durante acomodacao.");
        Parar_Motores(); return false;
      }
    } else desvioDesde = 0;
    delayMicroseconds(100);
  }
  return true;
}

// -------------------- MOVIMENTOS COM PI -------------------------
enum Tipo_Movimento { AXIAL, ROTACIONAL };

bool Executar_Movimento_PI(const char *nome, Tipo_Movimento tipo, uint32_t limite_ms,
                           bool manterRotacao = false, bool confirmarEngate = false) {
  Etapa = nome;
  Motor_A.ativo = (tipo == AXIAL);
  Motor_B.ativo = (tipo == AXIAL);
  Motor_Rotacao.ativo = (tipo == ROTACIONAL || manterRotacao);
  uint32_t inicio = millis();
  uint32_t dentroFaixaDesde = 0;
  uint32_t ultimaMelhoria = inicio;
  int melhorErro = 100000;
  uint32_t desvioCorredorDesde = 0;
  // Historico curto para diferenciar parada mecanica de ruido do ADC.
  float amostrasA[Amostras_Janela_Engate] = {0};
  float amostrasB[Amostras_Janela_Engate] = {0};
  uint32_t temposAmostra[Amostras_Janela_Engate] = {0};
  int proximaAmostra = 0;
  int quantidadeAmostras = 0;
  uint32_t ultimaAmostra = 0;
  float ultimoProgressoA = 0, ultimoProgressoB = 0;
  float ultimaFaixaA = 0, ultimaFaixaB = 0;
  // A ré usa curso axial curto, não aplica confirmação alternativa.
  bool engateDeCursoCompleto = confirmarEngate && tipo == AXIAL &&
    abs(Motor_A.alvo - Neutro_A) >= 30 &&
    abs(Motor_B.alvo - Neutro_B) >= 30;
  Ultimo_Diagnostico_ms = inicio;

  Serial.printf("ETAPA: %s | A=%d B=%d Rot=%d\n",
    nome, Motor_A.alvo, Motor_B.alvo, Motor_Rotacao.alvo);
  while (millis() - inicio < limite_ms) {
    if (Checar_Cancelamento()) return false;
    Atualizar_Controle();
    if (!Verificar_Sensores()) {
      Serial.printf("FALHA_SENSOR na etapa %s\n", nome);
      Parar_Motores(); return false;
    }
    uint32_t agora = millis();
    int ea = abs(Motor_A.alvo - Arredondar(Motor_A.pos));
    int eb = abs(Motor_B.alvo - Arredondar(Motor_B.pos));
    int er = abs(Motor_Rotacao.alvo - Arredondar(Motor_Rotacao.pos));
    // Usa o mesmo estado COM HISTERESE que desligou cada motor.
    // Conferir somente erro <= tolerancia aqui reproduziria a falha antiga:
    // PI para em +/-9, leitura acomoda em +/-10, e a etapa nunca termina.
    bool atingido = (tipo == AXIAL) ?
      (Motor_A.chegou && Motor_B.chegou &&
       ea <= Tolerancia_AB + Histerese_AB && eb <= Tolerancia_AB + Histerese_AB) :
      (Motor_Rotacao.chegou && er <= Tolerancia_Rotacao + Histerese_Rotacao);

    // Durante a rotacao de selecao, o neutro de A/B deve se conservar.
    // Usa persistencia, nunca uma leitura instantanea.
    if (tipo == ROTACIONAL &&
        (abs(Arredondar(Motor_A.pos) - Neutro_A) > Margem_Neutro + 5 ||
         abs(Arredondar(Motor_B.pos) - Neutro_B) > Margem_Neutro + 5)) {
      if (desvioCorredorDesde == 0) desvioCorredorDesde = agora;
      if (agora - desvioCorredorDesde > 200) {
        Serial.println("FALHA: A/B sairam do neutro durante a selecao.");
        Parar_Motores(); return false;
      }
    } else desvioCorredorDesde = 0;

    // Durante engates 1/2, a rotacao e corrigida pelo PI;
    // nao deve deixar o corredor selecionado por um tempo prolongado.
    if (tipo == AXIAL && manterRotacao && er > Margem_Seguranca_Corredor) {
      if (desvioCorredorDesde == 0) desvioCorredorDesde = agora;
      if (agora - desvioCorredorDesde > 400) {
        Serial.println("FALHA: corredor rotacional nao foi mantido.");
        Parar_Motores(); return false;
      }
    } else if (tipo == AXIAL) desvioCorredorDesde = 0;

    if (tipo == AXIAL && manterRotacao) atingido = atingido && er <= Margem_Seguranca_Corredor;

    if (atingido) {
      if (dentroFaixaDesde == 0) dentroFaixaDesde = agora;
      if (agora - dentroFaixaDesde >= Tempo_Confirmacao_ms) {
        Desligar_Axiais();
        if (tipo == AXIAL && !manterRotacao) Desligar(Motor_Rotacao);
        Serial.printf("OK: %s | A=%d B=%d Rot=%d\n", nome,
          Arredondar(Motor_A.pos), Arredondar(Motor_B.pos), Arredondar(Motor_Rotacao.pos));
        return true;
      }
    } else dentroFaixaDesde = 0;

    // 1/2/3/4: a posicao real de engate pode ficar antes do batente
    // registrado durante a calibracao. O PI ainda busca o alvo inteiro,
    // mas paramos se A/B percorreram curso relevante e ESTABILIZARAM.
    // Curso curto continua sendo falha: cada motor >=55% e media >=65%.
    if (engateDeCursoCompleto && !atingido) {
      float cursoA = fabsf((float)Motor_A.alvo - Neutro_A);
      float cursoB = fabsf((float)Motor_B.alvo - Neutro_B);
      float progressoA = (Motor_A.pos - Neutro_A) * Sinal(Motor_A.alvo - Neutro_A) / cursoA;
      float progressoB = (Motor_B.pos - Neutro_B) * Sinal(Motor_B.alvo - Neutro_B) / cursoB;
      ultimoProgressoA = progressoA;
      ultimoProgressoB = progressoB;
      // O ruido causa quedas momentaneas abaixo da faixa mesmo quando
      // o eixo parou fisicamente perto do engate. Coletamos amostras
      // sem reiniciar a janela por cada leitura; a decisao utiliza a
      // POSICAO MEDIA do periodo, e nao um pico individual.
      bool corredorValido = !manterRotacao || er <= Margem_Seguranca_Corredor;
      if (ultimaAmostra == 0 || agora - ultimaAmostra >= Intervalo_Janela_Engate_ms) {
        ultimaAmostra = agora;
        amostrasA[proximaAmostra] = Motor_A.pos;
        amostrasB[proximaAmostra] = Motor_B.pos;
        temposAmostra[proximaAmostra] = agora;
        proximaAmostra = (proximaAmostra + 1) % Amostras_Janela_Engate;
        if (quantidadeAmostras < Amostras_Janela_Engate) quantidadeAmostras++;

        if (quantidadeAmostras == Amostras_Janela_Engate &&
            agora - inicio >= Tempo_Minimo_Engate_ms) {
          // proximaAmostra aponta para o elemento MAIS ANTIGO.
          int primeiro = proximaAmostra;
          if (agora - temposAmostra[primeiro] >=
              (Amostras_Janela_Engate - 2) * Intervalo_Janela_Engate_ms) {
            float minA = amostrasA[primeiro], maxA = minA;
            float minB = amostrasB[primeiro], maxB = minB;
            float mediaInicialA = 0, mediaFinalA = 0;
            float mediaInicialB = 0, mediaFinalB = 0;
            for (int i = 0; i < Amostras_Janela_Engate; ++i) {
              int idx = (primeiro + i) % Amostras_Janela_Engate;
              minA = fminf(minA, amostrasA[idx]);
              maxA = fmaxf(maxA, amostrasA[idx]);
              minB = fminf(minB, amostrasB[idx]);
              maxB = fmaxf(maxB, amostrasB[idx]);
              if (i < 4) {
                mediaInicialA += amostrasA[idx] * 0.25f;
                mediaInicialB += amostrasB[idx] * 0.25f;
              }
              if (i >= Amostras_Janela_Engate - 4) {
                mediaFinalA += amostrasA[idx] * 0.25f;
                mediaFinalB += amostrasB[idx] * 0.25f;
              }
            }
            ultimaFaixaA = maxA - minA;
            ultimaFaixaB = maxB - minB;
            bool paradoA = ultimaFaixaA <= Faixa_Janela_A_ADC &&
              fabsf(mediaFinalA - mediaInicialA) <= Variacao_Medias_Engate_ADC;
            bool paradoB = ultimaFaixaB <= Faixa_Janela_B_ADC &&
              fabsf(mediaFinalB - mediaInicialB) <= Variacao_Medias_Engate_ADC;
            // A media das amostras recentes e mais confiavel do que
            // o progresso pontual, sobretudo com curso curto de A/B.
            float mediaProgressoA = (mediaFinalA - Neutro_A) *
              Sinal(Motor_A.alvo - Neutro_A) / cursoA;
            float mediaProgressoB = (mediaFinalB - Neutro_B) *
              Sinal(Motor_B.alvo - Neutro_B) / cursoB;
            bool cursoConfirmado =
              mediaProgressoA >= Fracao_Minima_Engate &&
              mediaProgressoB >= Fracao_Minima_Engate &&
              (mediaProgressoA + mediaProgressoB) * 0.5f >= Fracao_Media_Engate &&
              mediaProgressoA <= Fracao_Maxima_Engate &&
              mediaProgressoB <= Fracao_Maxima_Engate;
            if (paradoA && paradoB && cursoConfirmado && corredorValido) {
              float posA = Motor_A.pos, posB = Motor_B.pos;
              Desligar_Axiais(); // acomodacao axial SEM liberar a rotacao
              if (!Esperar_Ativo(100)) return false;
              float posSoltaA = Motor_A.pos, posSoltaB = Motor_B.pos;
              float progressoSoltoA = (posSoltaA - Neutro_A) *
                Sinal(Motor_A.alvo - Neutro_A) / cursoA;
              float progressoSoltoB = (posSoltaB - Neutro_B) *
                Sinal(Motor_B.alvo - Neutro_B) / cursoB;
              if (fabsf(posSoltaA - posA) <= Variacao_Maxima_Solta_Engate_ADC &&
                  fabsf(posSoltaB - posB) <= Variacao_Maxima_Solta_Engate_ADC &&
                  progressoSoltoA >= Fracao_Minima_Engate &&
                  progressoSoltoB >= Fracao_Minima_Engate &&
                  (progressoSoltoA + progressoSoltoB) * 0.5f >= Fracao_Media_Engate &&
                  progressoSoltoA <= Fracao_Maxima_Engate &&
                  progressoSoltoB <= Fracao_Maxima_Engate &&
                  Verificar_Sensores() &&
                  (!manterRotacao || fabsf(Motor_Rotacao.pos - Motor_Rotacao.alvo) <= Margem_Seguranca_Corredor)) {
                Serial.printf("POSICAO_ESTAVEL_COMPATIVEL_ENGATE: %s | A=%d/%d (%.0f%%) | B=%d/%d (%.0f%%) | Rot=%d/%d | faixaA=%.1f faixaB=%.1f\n",
                  nome, Arredondar(posSoltaA), Motor_A.alvo, progressoSoltoA * 100.0f,
                  Arredondar(posSoltaB), Motor_B.alvo, progressoSoltoB * 100.0f,
                  Arredondar(Motor_Rotacao.pos), Motor_Rotacao.alvo,
                  ultimaFaixaA, ultimaFaixaB);
                return true;
              }
              Serial.printf("FALHA: recuo apos desligar em %s | A %.1f B %.1f | progresso_solto=%.0f/%.0f%%\n",
                nome, posSoltaA - posA, posSoltaB - posB, progressoSoltoA * 100.0f, progressoSoltoB * 100.0f);
              Parar_Motores();
              return false;
            }
          }
        }
      }
    }

    // Diagnostico de motor travado com progresso medido ao longo do tempo,
    // apenas se a posicao ainda nao entrou na tolerancia.
    int erro = (tipo == AXIAL) ? ea + eb : er;
    if (erro < melhorErro - Progresso_Minimo_ADC || melhorErro == 100000) {
      melhorErro = erro;
      ultimaMelhoria = agora;
    }
    if (!atingido && agora - ultimaMelhoria > Tempo_Sem_Progresso_ms) {
      Serial.printf("FALHA: sem progresso em %s | erros A=%d B=%d Rot=%d | progresso=%.0f/%.0f%% | faixaA/B=%.1f/%.1f\n",
        nome, ea, eb, er, ultimoProgressoA * 100.0f, ultimoProgressoB * 100.0f,
        ultimaFaixaA, ultimaFaixaB);
      Parar_Motores(); return false;
    }

    if (agora - Ultimo_Diagnostico_ms >= Tempo_Diagnostico_ms) {
      Ultimo_Diagnostico_ms = agora;
      Serial.printf("%s | A %d/%d pwm=%d | B %d/%d pwm=%d | Rot %d/%d pwm=%d\n",
        nome, Arredondar(Motor_A.pos), Motor_A.alvo, Motor_A.pwmAplicado,
        Arredondar(Motor_B.pos), Motor_B.alvo, Motor_B.pwmAplicado,
        Arredondar(Motor_Rotacao.pos), Motor_Rotacao.alvo, Motor_Rotacao.pwmAplicado);
    }
    delayMicroseconds(100);
  }
  Serial.printf("FALHA: tempo excedido em %s\n", nome);
  Parar_Motores(); return false;
}

// Confirma o neutro depois da acomodacao mecanica, sem um unico ADC
// instantaneo invalidar uma etapa que o proprio PI ja concluiu.
// A mesma margem de 15 ADC e usada para vigiar A/B durante a rotacao.
// A/B ficam soltos; a malha rotacional segue ativa se a manobra a habilitou.
bool Neutro_Confirmado() {
  const int Margem_Confirmacao_ADC = Margem_Neutro + 5; // 15 ADC
  const uint32_t Tempo_Amostragem_ms = 180;
  const uint32_t Ignorar_Inicio_ms = 60;
  float somaA = 0.0f, somaB = 0.0f;
  int amostras = 0;
  uint32_t inicio = millis();

  while (millis() - inicio < Tempo_Amostragem_ms) {
    if (Checar_Cancelamento()) return false;
    Atualizar_Controle();
    if (!Verificar_Sensores()) {
      Serial.println("FALHA_NEUTRO: sensor A/B fora da faixa eletrica.");
      Parar_Motores(); return false;
    }
    if (millis() - inicio >= Ignorar_Inicio_ms) {
      somaA += Motor_A.pos;
      somaB += Motor_B.pos;
      ++amostras;
    }
    delayMicroseconds(1000);
  }
  if (amostras == 0) return false;

  float mediaA = somaA / amostras;
  float mediaB = somaB / amostras;
  float erroA = fabsf(mediaA - Neutro_A);
  float erroB = fabsf(mediaB - Neutro_B);
  bool ok = erroA <= Margem_Confirmacao_ADC &&
            erroB <= Margem_Confirmacao_ADC;

  Serial.printf("CONFIRMACAO_NEUTRO | A=%.1f/%d erro=%.1f | B=%.1f/%d erro=%.1f | margem=+/- %d | %s\n",
    mediaA, Neutro_A, erroA, mediaB, Neutro_B, erroB,
    Margem_Confirmacao_ADC, ok ? "OK" : "FORA_DA_FAIXA");
  if (!ok)
    Serial.println("FALHA_NEUTRO: movimento rotacional bloqueado; conferir A/B antes de repetir.");
  return ok;
}

bool Mover_AB(int alvoA, int alvoB, int referenciaRot, bool manterRot, const char *nome,
              bool confirmarEngate = false) {
  // Preserva filtro e PI rotacional na transicao entre etapas.
  Configurar_Alvo(Motor_A, alvoA, Tolerancia_AB, Histerese_AB);
  Configurar_Alvo(Motor_B, alvoB, Tolerancia_AB, Histerese_AB);
  if (!Motor_Rotacao.ativo || Motor_Rotacao.alvo != referenciaRot)
    Configurar_Alvo(Motor_Rotacao, referenciaRot, Tolerancia_Rotacao, Histerese_Rotacao);
  return Executar_Movimento_PI(nome, AXIAL, Tempo_Maximo_Axial_ms, manterRot, confirmarEngate);
}

bool Mover_Rotacao(int alvoR, const char *nome) {
  if (!Neutro_Confirmado()) {
    Serial.println("FALHA: nao rotaciona sem A/B no neutro.");
    Parar_Motores(); return false;
  }
  Configurar_Alvo(Motor_Rotacao, alvoR, Tolerancia_Rotacao, Histerese_Rotacao);
  return Executar_Movimento_PI(nome, ROTACIONAL, Tempo_Maximo_Rotacao_ms);
}

// ---------------------- CALIBRACAO ------------------------------
// Busca simples do batente com PWM fixo. Enquanto nao conhecemos o curso,
// ainda nao existe alvo de posicao para o PI. A/B sao independentes.
// Ao parar, cada motor recebe comando zero imediatamente.
// Busca axial com confirmacao por medias de 25 ms.
// Se o eixo JA estiver no inferior, a ausencia de movimento e aceita
// APENAS nessa primeira busca. O superior precisa comprovar curso real.
// Isso evita que ruido ADC reinicie indefinidamente a deteccao do batente.
bool Buscar_Batente_AB(bool subir, int &valorA, int &valorB, bool manterRotacao = false) {
  Desligar_Axiais();
  Motor_A.alvoValido = Motor_B.alvoValido = false; // busca em malha aberta
  if (!manterRotacao) { Desligar(Motor_Rotacao); Ler_Media_Inicial(); }
  uint32_t desvioDesde = 0;

  const uint32_t Janela_Leitura_ms = 25;
  const uint32_t Tempo_Minimo_Busca_ms = 350;
  const uint32_t Tempo_Estabilidade_ms = 300;
  const float Diferenca_Progresso_ADC = 5.0f;
  const float Curso_Para_Confirmar_Movimento = 8.0f;
  const float Curso_Minimo_Busca_Superior = 25.0f;

  int direcaoA = subir ? Sentido_Subida_A : -Sentido_Subida_A;
  int direcaoB = subir ? Sentido_Subida_B : -Sentido_Subida_B;
  float inicioA = Motor_A.pos, inicioB = Motor_B.pos;
  float referenciaA = inicioA, referenciaB = inicioB;
  uint32_t inicio = millis();
  uint32_t ultimaMudancaA = inicio, ultimaMudancaB = inicio;
  uint32_t inicioJanela = inicio;
  bool moveuA = false, moveuB = false;
  bool prontoA = false, prontoB = false;
  bool iniciouNoInferiorA = false, iniciouNoInferiorB = false;
  float somaA = 0, somaB = 0;
  int quantidade = 0;

  Serial.printf("BUSCA_AXIAL_%s | inicio A=%d B=%d\n",
    subir ? "SUPERIOR" : "INFERIOR", Arredondar(inicioA), Arredondar(inicioB));
  Acionar(Motor_A, direcaoA, PWM_Calibracao);
  Acionar(Motor_B, direcaoB, PWM_Calibracao);

  while (millis() - inicio < Tempo_Maximo_Calibracao_ms) {
    if (Checar_Cancelamento()) return false;
    if ((uint32_t)(micros() - Ultimo_Ciclo_us) >= Periodo_Controle_us) {
      uint32_t agoraUs = micros();
      float dt = constrain((agoraUs - Ultimo_Ciclo_us) * 1e-6f, 0.0005f, 0.005f);
      Ultimo_Ciclo_us = agoraUs;
      Ler_Sensores();
      if (manterRotacao) Atualizar_Motor_PI(Motor_Rotacao, dt);
      Registrar_Telemetria();
      somaA += Motor_A.pos;
      somaB += Motor_B.pos;
      ++quantidade;
    }
    uint32_t agora = millis();
    if (!Verificar_Sensores()) {
      Serial.println("FALHA: potenciometro fora da faixa na calibracao axial.");
      Parar_Motores(); return false;
    }
    if (manterRotacao && fabsf(Motor_Rotacao.pos - Motor_Rotacao.alvo) > Margem_Seguranca_Corredor) {
      if (!desvioDesde) desvioDesde = agora;
      if (agora - desvioDesde > 400) {
        Serial.println("FALHA: corredor perdido na calibracao 1/2.");
        Parar_Motores(); return false;
      }
    } else desvioDesde = 0;
    if (agora - inicioJanela >= Janela_Leitura_ms && quantidade > 0) {
      float mediaA = somaA / quantidade;
      float mediaB = somaB / quantidade;
      somaA = somaB = 0;
      quantidade = 0;
      inicioJanela = agora;

      if (!prontoA) {
        if (fabsf(mediaA - inicioA) >= Curso_Para_Confirmar_Movimento)
          moveuA = true;
        if (fabsf(mediaA - referenciaA) >= Diferenca_Progresso_ADC) {
          referenciaA = mediaA;
          ultimaMudancaA = agora;
        }
        if (agora - inicio >= Tempo_Minimo_Busca_ms &&
            agora - ultimaMudancaA >= Tempo_Estabilidade_ms) {
          // A primeira busca pode iniciar no batente inferior.
          // Na busca superior, A obrigatoriamente precisa ter se movido.
          if (!subir || (moveuA && fabsf(mediaA - inicioA) >= Curso_Minimo_Busca_Superior)) {
            prontoA = true;
            iniciouNoInferiorA = !moveuA;
            valorA = Arredondar(mediaA);
            Acionar(Motor_A, 0, 0);
            Serial.printf("AXIAL_A_%s | ADC=%d | moveu=%d\n",
              subir ? "SUPERIOR" : "INFERIOR", valorA, moveuA ? 1 : 0);
          }
        }
      }
      if (!prontoB) {
        if (fabsf(mediaB - inicioB) >= Curso_Para_Confirmar_Movimento)
          moveuB = true;
        if (fabsf(mediaB - referenciaB) >= Diferenca_Progresso_ADC) {
          referenciaB = mediaB;
          ultimaMudancaB = agora;
        }
        if (agora - inicio >= Tempo_Minimo_Busca_ms &&
            agora - ultimaMudancaB >= Tempo_Estabilidade_ms) {
          if (!subir || (moveuB && fabsf(mediaB - inicioB) >= Curso_Minimo_Busca_Superior)) {
            prontoB = true;
            iniciouNoInferiorB = !moveuB;
            valorB = Arredondar(mediaB);
            Acionar(Motor_B, 0, 0);
            Serial.printf("AXIAL_B_%s | ADC=%d | moveu=%d\n",
              subir ? "SUPERIOR" : "INFERIOR", valorB, moveuB ? 1 : 0);
          }
        }
      }
    }

    if (prontoA && prontoB) {
      Desligar_Axiais();
      if (manterRotacao && fabsf(Motor_Rotacao.pos - Motor_Rotacao.alvo) > Margem_Seguranca_Corredor) {
        Serial.println("FALHA: batentes axiais medidos fora do corredor 1/2.");
        Parar_Motores(); return false;
      }
      if (!subir && (iniciouNoInferiorA || iniciouNoInferiorB))
        Serial.println("INFERIOR_INICIAL: um ou ambos os motores ja estavam no limite; validando no superior.");
      Serial.printf("BATENTE %s: A=%d B=%d\n", subir ? "SUPERIOR" : "INFERIOR", valorA, valorB);
      return true;
    }
    delayMicroseconds(150);
  }
  Parar_Motores();
  Serial.printf("FALHA_BATENTE_%s | movimento A=%d B=%d | pos A=%d B=%d\n",
    subir ? "SUPERIOR" : "INFERIOR", moveuA ? 1 : 0, moveuB ? 1 : 0,
    Arredondar(Motor_A.pos), Arredondar(Motor_B.pos));
  return false;
}

// A referencia rotacional de 3/4 e buscada ATIVAMENTE, sempre com A/B neutros.
// Filtra ruido ADC por medias de janelas de 30 ms, nao por leituras isoladas.
// Primeira busca (3/4): pode estar NO batente, sem haver deslocamento.
// Segunda busca (1/2): PRECISA demonstrar deslocamento real desde 3/4.
// NAO substitui a verificacao mecanica nem protecao por corrente.
bool Buscar_Batente_Rotacao(int sentidoEletrico, int &valor, bool exigirCurso = false) {
  if (!Neutro_Confirmado()) {
    Serial.println("FALHA: calibracao rotacional exige A/B no neutro.");
    return false;
  }
  Parar_Motores();
  Ler_Media_Inicial();

  const uint32_t Janela_ms = 30;
  const uint32_t Tempo_Minimo_ms = 450;
  const uint32_t Estabilidade_ms = 300;
  const uint32_t Tempo_Maximo_Batente_ms = 2800;
  const float Limite_Mudanca_Media_ADC = 4.0f;
  const float Curso_Minimo_Real_ADC = 12.0f;

  float posInicial = Motor_Rotacao.pos;
  float referenciaEstabilidade = posInicial;
  float mediaAtual = posInicial;
  float soma = 0.0f;
  int quantidade = 0;
  uint32_t inicio = millis();
  uint32_t inicioJanela = inicio;
  uint32_t ultimaMudanca = inicio;
  uint32_t ultimoDiagnostico = inicio;

  Serial.printf("BUSCA_ROTACIONAL_%s | inicio=%d | sentidoEletrico=%d\n",
    exigirCurso ? "12_MAXIMO" : "34_INICIAL", Arredondar(posInicial), sentidoEletrico);
  Motor_Rotacao.alvoValido = false;
  Acionar(Motor_Rotacao, sentidoEletrico, PWM_Referencia);

  while (millis() - inicio < Tempo_Maximo_Batente_ms) {
    if (Checar_Cancelamento()) return false;
    if ((uint32_t)(micros() - Ultimo_Ciclo_us) >= Periodo_Controle_us) {
      Ultimo_Ciclo_us = micros();
      Ler_Sensores();
      Registrar_Telemetria();
      soma += Motor_Rotacao.pos;
      ++quantidade;
    }
    uint32_t agora = millis();
    if (!Verificar_Sensores()) {
      Serial.println("FALHA: potenciometro fora da faixa na busca rotacional.");
      Parar_Motores(); return false;
    }
    if (agora - inicioJanela >= Janela_ms && quantidade > 0) {
      mediaAtual = soma / quantidade;
      soma = 0.0f;
      quantidade = 0;
      inicioJanela = agora;

      // So um deslocamento consistente da MEDIA de 30 ms reinicia a estabilidade.
      // Picos instantaneos de 10-20 ADC deixam de ser confundidos com movimento.
      if (fabsf(mediaAtual - referenciaEstabilidade) >= Limite_Mudanca_Media_ADC) {
        referenciaEstabilidade = mediaAtual;
        ultimaMudanca = agora;
      }

      bool tempoMinimo = agora - inicio >= Tempo_Minimo_ms;
      bool parou = agora - ultimaMudanca >= Estabilidade_ms;
      bool moveu = fabsf(mediaAtual - posInicial) >= Curso_Minimo_Real_ADC;
      if (tempoMinimo && parou) {
        // Nunca confirmar o extremo de 1/2 se o motor nao demonstrou curso.
        if (exigirCurso && !moveu) {
          Parar_Motores();
          Serial.printf("FALHA_ROTACAO_SEM_CURSO | inicial=%d atual=%d delta=%.1f | minimo=%.1f\n",
            Arredondar(posInicial), Arredondar(mediaAtual),
            fabsf(mediaAtual - posInicial), Curso_Minimo_Real_ADC);
          return false;
        }
        valor = Arredondar(mediaAtual); // ANTES de retirar a forca: a mola pode retornar
        Parar_Motores();
        Serial.printf("BATENTE_ROTACIONAL_%s | ADC=%d | deslocamento=%.1f | %s\n",
          exigirCurso ? "12_MAXIMO" : "34_INICIAL", valor,
          mediaAtual - posInicial,
          fabsf(mediaAtual - posInicial) >= 5.0f ? "COM_MOVIMENTO" : "SEM_DESLOCAMENTO_SIGNIFICATIVO");
        return true;
      }
    }

    if (agora - ultimoDiagnostico >= 250) {
      ultimoDiagnostico = agora;
      Serial.printf("ROT_%s | media=%d inicial=%d delta=%d | estavel=%lu ms | PWM=%d\n",
        exigirCurso ? "12" : "34", Arredondar(mediaAtual), Arredondar(posInicial),
        Arredondar(mediaAtual - posInicial),
        (unsigned long)(agora - ultimaMudanca), Motor_Rotacao.pwmAplicado);
    }
    delayMicroseconds(150);
  }
  Parar_Motores();
  Serial.printf("FALHA_BATENTE_ROTACIONAL_%s | inicial=%d final=%d | ultima_mudanca=%lu ms\n",
    exigirCurso ? "12" : "34", Arredondar(posInicial), Arredondar(mediaAtual),
    (unsigned long)(millis() - ultimaMudanca));
  return false;
}

bool Calibracao() {
  Executando = true; Calibrado = false; Cancelado = false; Marcha_Atual = '?';
  Parar_Motores(); Ler_Media_Inicial();
  Motor_A.alvoValido = Motor_B.alvoValido = Motor_Rotacao.alvoValido = false;
  Serial.println("=== CALIBRACAO: 4/3 -> neutro -> curso rotacional -> 75% -> 2/1 -> neutro -> 3/4 ===");
  Serial.println("Iniciar na canaleta 3/4, como na calibracao original.");

  bool ok = Buscar_Batente_AB(false, Extremo_Inferior_A, Extremo_Inferior_B) &&
            Buscar_Batente_AB(true, Extremo_Superior_A, Extremo_Superior_B);
  if (ok && (abs(Extremo_Superior_A - Extremo_Inferior_A) < 35 ||
             abs(Extremo_Superior_B - Extremo_Inferior_B) < 35)) {
    Serial.println("FALHA: curso axial insuficiente para calibracao."); ok = false;
  }
  if (ok) {
    Posicoes_Marchas[3].a = Extremo_Superior_A;
    Posicoes_Marchas[3].b = Extremo_Superior_B;
    Posicoes_Marchas[4].a = Extremo_Inferior_A;
    Posicoes_Marchas[4].b = Extremo_Inferior_B;
    Motor_A.polaridadeADC = Sinal(Extremo_Superior_A - Extremo_Inferior_A) * Sentido_Subida_A;
    Motor_B.polaridadeADC = Sinal(Extremo_Superior_B - Extremo_Inferior_B) * Sentido_Subida_B;
    // Mantem o calculo original, aplicando depois 10% do curso no sentido superior.
    int Neutro_Calculado_A = (Extremo_Inferior_A + Extremo_Superior_A) / 2 - 5;
    int Neutro_Calculado_B = (Extremo_Inferior_B + Extremo_Superior_B) / 2 + 5;
    int Ajuste_Neutro_A = Arredondar(Fracao_Neutro_Acima *
                            (Extremo_Superior_A - Extremo_Inferior_A));
    int Ajuste_Neutro_B = Arredondar(Fracao_Neutro_Acima *
                            (Extremo_Superior_B - Extremo_Inferior_B));
    Neutro_A = Neutro_Calculado_A + Ajuste_Neutro_A;
    Neutro_B = Neutro_Calculado_B + Ajuste_Neutro_B;
    Serial.printf("NEUTRO AJUSTADO (%.0f%% acima) | A %d -> %d (%+d) | B %d -> %d (%+d)\n",
      Fracao_Neutro_Acima * 100.0f, Neutro_Calculado_A, Neutro_A, Ajuste_Neutro_A,
      Neutro_Calculado_B, Neutro_B, Ajuste_Neutro_B);
    ok = Mover_AB(Neutro_A, Neutro_B, Arredondar(Motor_Rotacao.pos), false, "NEUTRO_CALIBRACAO");
    if (ok) ok = Neutro_Confirmado();
  }
  if (ok) ok = Buscar_Batente_Rotacao(-Sentido_Rotacao_12, Rotacao_34, false);
  if (ok) ok = Buscar_Batente_Rotacao(Sentido_Rotacao_12, Rotacao_12_Maxima, true);
  if (ok && abs(Rotacao_12_Maxima - Rotacao_34) < 12) {
    Serial.println("FALHA: curso rotacional insuficiente. Verifique potenciometro e mecanismo.");
    ok = false;
  }
  if (ok) {
    Motor_Rotacao.polaridadeADC = Sinal(Rotacao_12_Maxima - Rotacao_34) * Sentido_Rotacao_12;
    Alvo_Rotacao_12 = Rotacao_34 + Arredondar(Fracao_Rotacao_12 * (Rotacao_12_Maxima - Rotacao_34));
    Alvo_Rotacao_Re = Rotacao_34 + Arredondar(Fracao_Rotacao_Re * (Rotacao_12_Maxima - Rotacao_34));
    ok = Mover_Rotacao(Alvo_Rotacao_12, "CALIBRAR_12_ROTACAO_75_PORCENTO");
  }
  if (ok) ok = Buscar_Batente_AB(false, Posicoes_Marchas[2].a, Posicoes_Marchas[2].b, true);
  if (ok) ok = Buscar_Batente_AB(true, Posicoes_Marchas[1].a, Posicoes_Marchas[1].b, true);
  if (ok) {
    // O neutro comum precisa estar dentro dos DOIS cursos, com a mesma polaridade.
    int cursoA = Posicoes_Marchas[1].a - Posicoes_Marchas[2].a;
    int cursoB = Posicoes_Marchas[1].b - Posicoes_Marchas[2].b;
    bool valido = abs(cursoA) >= 35 && abs(cursoB) >= 35 &&
      Sinal(cursoA) == Sinal(Extremo_Superior_A - Extremo_Inferior_A) &&
      Sinal(cursoB) == Sinal(Extremo_Superior_B - Extremo_Inferior_B) &&
      (Posicoes_Marchas[1].a - Neutro_A) * Sinal(cursoA) > Margem_Neutro &&
      (Neutro_A - Posicoes_Marchas[2].a) * Sinal(cursoA) > Margem_Neutro &&
      (Posicoes_Marchas[1].b - Neutro_B) * Sinal(cursoB) > Margem_Neutro &&
      (Neutro_B - Posicoes_Marchas[2].b) * Sinal(cursoB) > Margem_Neutro;
    if (!valido) { Serial.println("FALHA: curso 1/2 ou neutro comum incoerente."); ok = false; }
  }
  if (ok) ok = Mover_AB(Neutro_A, Neutro_B, Alvo_Rotacao_12, true, "NEUTRO_APOS_CALIBRAR_12");
  if (ok) ok = Mover_Rotacao(Rotacao_34, "RETORNO_ATIVO_34");
  if (ok) {
    for (int m = 1; m <= 4; ++m)
      Serial.printf("ALVO_CALIBRADO marcha=%d A=%d B=%d\n", m, Posicoes_Marchas[m].a, Posicoes_Marchas[m].b);
  }
  Parar_Motores();
  if (ok) {
    Calibrado = true; Marcha_Atual = 'N';
    Serial.printf("CALIBRADO | inferior A/B=%d/%d | superior A/B=%d/%d | neutro=%d/%d\n",
      Extremo_Inferior_A, Extremo_Inferior_B, Extremo_Superior_A, Extremo_Superior_B, Neutro_A, Neutro_B);
    Serial.printf("ROTACAO 3/4=%d | 1/2 maxima=%d | alvo 1/2=%d (%.0f%%) | re=%d\n",
      Rotacao_34, Rotacao_12_Maxima, Alvo_Rotacao_12, Fracao_Rotacao_12*100.0f, Alvo_Rotacao_Re);
  } else Serial.println("CALIBRACAO INTERROMPIDA: verificar ultimo diagnostico.");
  Executando = false;
  return ok;
}

// ----------------------- ENGATES --------------------------------
bool Troca_Direta(char atual, char destino) {
  return (atual == '1' && destino == '2') || (atual == '2' && destino == '1') ||
         (atual == '3' && destino == '4') || (atual == '4' && destino == '3');
}

int Alvo_Rotacao_Marcha(char marcha) {
  if (marcha == '1' || marcha == '2') return Alvo_Rotacao_12;
  if (marcha == 'R') return Alvo_Rotacao_Re;
  return Rotacao_34;
}

// Libera o eixo axial antes de qualquer mudanca de corredor rotacional.
// Para 2a/4a, quando uma rotacao sera necessaria, faz uma pequena
// sobrepassagem para o lado SUPERIOR e volta descendo ao neutro.
// Nao usa PWM direto: preserva o PI do codigo que ja funcionou.
bool Retornar_Ao_Neutro(int manterRotacao, bool sobrepassar, const char *etapaFinal) {
  if (sobrepassar) {
    // Limita a sobrepassagem a menos da metade do neutro ate o superior.
    // Limita pelo menor curso superior das duas canaletas (1a/3a).
    int limiteA = (int)floorf(0.45f * min(abs(Posicoes_Marchas[1].a - Neutro_A), abs(Posicoes_Marchas[3].a - Neutro_A)));
    int limiteB = (int)floorf(0.45f * min(abs(Posicoes_Marchas[1].b - Neutro_B), abs(Posicoes_Marchas[3].b - Neutro_B)));
    int avancoA = min(Avanco_Acima_Neutro_ADC, limiteA);
    int avancoB = min(Avanco_Acima_Neutro_ADC, limiteB);

    // Se o curso for muito curto, nao insiste em um alvo impossivel.
    if (avancoA > Tolerancia_AB + 2 && avancoB > Tolerancia_AB + 2) {
      int alvoAcimaA = Neutro_A + Sinal(Extremo_Superior_A - Extremo_Inferior_A) * avancoA;
      int alvoAcimaB = Neutro_B + Sinal(Extremo_Superior_B - Extremo_Inferior_B) * avancoB;
      Serial.printf("SOBREPASSAGEM_NEUTRO: A=%d B=%d -> retorno A=%d B=%d\n",
        alvoAcimaA, alvoAcimaB, Neutro_A, Neutro_B);
      if (!Mover_AB(alvoAcimaA, alvoAcimaB, manterRotacao, true, "ACIMA_DO_NEUTRO"))
        return false;
    } else {
      Serial.println("AVISO: sobrepassagem reduzida pelo curso axial; indo diretamente ao neutro.");
    }
  }

  // Esta etapa comeca depois da sobrepassagem; e o movimento DESCENDO
  // que deixa A e B na posicao correta antes de liberar a rotacao.
  return Mover_AB(Neutro_A, Neutro_B, manterRotacao, true, etapaFinal);
}

bool Engatar_Marcha(char destino) {
  if (!Calibrado) { Serial.println("Calibre primeiro com C."); return false; }
  if (destino == Marcha_Atual) {
    Serial.println("Marcha solicitada ja selecionada. Use P para conferir posicoes.");
    return true;
  }
  Executando = true; Cancelado = false;
  Sustentar_Rotacao_Engatada = false;
  Desvio_Sustentacao_Desde = PWM_Sustentacao_Desde = 0;
  char origem = Marcha_Atual;
  int alvoRot = Alvo_Rotacao_Marcha(destino);
  int alvoA = Neutro_A, alvoB = Neutro_B;
  if (destino >= '1' && destino <= '4') {
    alvoA = Posicoes_Marchas[destino - '0'].a;
    alvoB = Posicoes_Marchas[destino - '0'].b;
  } else if (destino == 'R') {
    alvoA = Neutro_A + Arredondar(Fracao_Engate_Re * (Extremo_Superior_A - Neutro_A));
    alvoB = Neutro_B + Arredondar(Fracao_Engate_Re * (Extremo_Superior_B - Neutro_B));
  }

  Ler_Media_Inicial();
  bool direta = Troca_Direta(origem, destino);
  // Troca direta so e mantida se ainda estiver no corredor correspondente.
  // Se houve retorno da mola com o motor desligado, primeiro libera A/B.
  if (direta && abs(Arredondar(Motor_Rotacao.pos) - alvoRot) > Margem_Seguranca_Corredor) {
    Serial.println("Corredor mudou em repouso: executando troca via neutro.");
    direta = false;
  }
  Serial.printf("TROCA %c -> %c | %s\n", origem, destino, direta ? "DIRETA" : "VIA NEUTRO");
  Marcha_Atual = '?';
  bool ok = true;
  if (!direta) {
    // Enquanto retira a marcha anterior, segura a posicao rotacional atual.
    // Assim a mola nao puxa o seletor antes de A/B chegar ao neutro.
    int manter = (origem == '1' || origem == '2') ? Alvo_Rotacao_12 :
                 (origem == 'R' ? Alvo_Rotacao_Re : Rotacao_34);
    if (origem == '?' || origem == 'N' ||
        abs(Arredondar(Motor_Rotacao.pos) - manter) > Margem_Seguranca_Corredor) {
      // Se a mola ja deslocou o eixo, NAO tenta reencontrar o corredor
      // com uma marcha ainda engatada. Segura a posicao atual e libera A/B.
      manter = Arredondar(Motor_Rotacao.pos);
    }
    // O deslocamento extra e necessario somente ao SAIR da 2a/4a
    // quando o corredor rotacional precisa mudar ou ser recuperado.
    bool precisaRotacionar = Alvo_Rotacao_Marcha(origem) != alvoRot ||
      abs(Arredondar(Motor_Rotacao.pos) - alvoRot) > Margem_Seguranca_Corredor;
    bool sobrepassar = (origem == '2' || origem == '4') && precisaRotacionar;
    ok = Retornar_Ao_Neutro(manter, sobrepassar, "RETORNO_AO_NEUTRO");
    if (ok && !Neutro_Confirmado()) {
      Serial.println("FALHA: neutro nao confirmado apos retorno de A/B."); ok = false;
    }
    // NUNCA mover a selecao rotacional antes de confirmar o neutro.
    if (ok) ok = Mover_Rotacao(alvoRot, "SELECIONAR_CORREDOR");
  }
  // Engate axial com PI, sustentando o alvo rotacional durante a manobra.
  if (ok) ok = Mover_AB(alvoA, alvoB, alvoRot, true, "ENGATE_AXIAL", true);
  Desligar_Axiais();
  if (!ok) Parar_Motores();
  if (ok) {
    Marcha_Atual = destino;
    Sustentar_Rotacao_Engatada = true;
    Serial.printf("MOVIMENTO_ACEITO: marcha %c | A=%d B=%d Rot=%d (verificar engate mecanico)\n",
      destino, Arredondar(Motor_A.pos), Arredondar(Motor_B.pos), Arredondar(Motor_Rotacao.pos));
  } else {
    Marcha_Atual = '?';
    Serial.printf("ENGATE_INTERROMPIDO: marcha %c nao confirmada pela posicao.\n", destino);
  }
  Executando = false;
  return ok;
}

bool Colocar_Neutro() {
  if (!Calibrado) { Serial.println("Calibre primeiro com C."); return false; }
  Executando = true; Cancelado = false; Ler_Media_Inicial();
  Sustentar_Rotacao_Engatada = false;
  char origem = Marcha_Atual;
  bool precisaRotacionar = Alvo_Rotacao_Marcha(origem) != Rotacao_34 ||
    abs(Arredondar(Motor_Rotacao.pos) - Rotacao_34) > Margem_Seguranca_Corredor;
  bool sobrepassar = (origem == '2' || origem == '4') && precisaRotacionar;
  int manter = (origem == '1' || origem == '2') ? Alvo_Rotacao_12 :
               (origem == 'R' ? Alvo_Rotacao_Re : Arredondar(Motor_Rotacao.pos));
  if (abs(Arredondar(Motor_Rotacao.pos) - manter) > Margem_Seguranca_Corredor)
    manter = Arredondar(Motor_Rotacao.pos); // nunca reseleciona com marcha engatada
  Marcha_Atual = '?';
  bool ok = Retornar_Ao_Neutro(manter, sobrepassar, "NEUTRO_AXIAL");
  if (ok && Neutro_Confirmado()) ok = Mover_Rotacao(Rotacao_34, "ROTACAO_NEUTRO_34");
  else if (ok) { Serial.println("FALHA: neutro axial nao confirmado."); ok = false; }
  Parar_Motores();
  Marcha_Atual = ok ? 'N' : '?';
  if (ok) Serial.println("NEUTRO_ATINGIDO: axial e rotacao 3/4.");
  Executando = false;
  return ok;
}

// ----------------- D: SELETOR AUTOMATICO ------------------------
// A escolha de marcha so altera o comando enviado a Engatar_Marcha().
// Calibracao, PI e sequencias mecanicas sao AS MESMAS do modo manual.
float Perfil_Velocidade_D(uint32_t tempo_ms) {
  if (tempo_ms <= Fim_Rampa_1_ms) return Aceleracao_D_kmh_s * tempo_ms / 1000.0f;
  if (tempo_ms <= Fim_Rampa_2_ms) return 210.0f - Aceleracao_D_kmh_s * (tempo_ms - Fim_Rampa_1_ms) / 1000.0f;
  if (tempo_ms <= Fim_Perfil_D_ms) return 75.0f + Aceleracao_D_kmh_s * (tempo_ms - Fim_Rampa_2_ms) / 1000.0f;
  return 160.0f;
}

char Selecionar_Marcha_D(float velocidade, char atual) {
  switch (atual) {
    case '1': return velocidade >= Subida_12_kmh ? '2' : '1';
    case '2':
      if (velocidade <= Reducao_21_kmh) return '1';
      return velocidade >= Subida_23_kmh ? '3' : '2';
    case '3':
      if (velocidade <= Reducao_32_kmh) return '2';
      return velocidade >= Subida_34_kmh ? '4' : '3';
    case '4': return velocidade <= Reducao_43_kmh ? '3' : '4';
    default: return '1';
  }
}

void Desacoplar_Embreagem_SIM() {
  Alvo_Embreagem_SIM = 100.0f;
  PWM_Embreagem_SIM = 255;
  Integral_Embreagem_SIM = 0.0f;
  Erro_Anterior_Embreagem_SIM = 0.0f;
  ledcWrite(Canal_Embreagem_SIM, PWM_Embreagem_SIM);
}

void Atualizar_Embreagem_SIM() {
  // Manual permanece leve: nao acrescenta calculos de embreagem ao PI original.
  if (!Modo_D && !Troca_Em_D) {
    Posicao_Embreagem_SIM = 100.0f;
    Alvo_Embreagem_SIM = 100.0f;
    return;
  }
  static uint32_t anterior_us = 0;
  uint32_t agora_us = micros();
  if (anterior_us == 0) { anterior_us = agora_us; return; }
  uint32_t intervalo_us = agora_us - anterior_us;
  if (intervalo_us < Periodo_Controle_us) return;
  anterior_us = agora_us;
  float dt = constrain(intervalo_us * 1.0e-6f, 0.001f, 0.02f);
  // Planta VIRTUAL de 1a ordem, sem sensor fisico. PWM 255 = desacoplada.
  Posicao_Embreagem_SIM +=
      (PWM_Embreagem_SIM * (100.0f / 255.0f) - Posicao_Embreagem_SIM) *
      (1.0f - expf(-dt / 0.12f));
  float desejado = 100.0f;
  if (Modo_D && !Troca_Em_D && !Cancelado &&
      Marcha_Atual >= '1' && Marcha_Atual <= '4') {
    // Partida suave ate 5 km/h. Durante demais marchas permanece acoplada.
    desejado = Marcha_Atual == '1' ?
      100.0f * (1.0f - constrain(Velocidade_SIM_kmh / 5.0f, 0.0f, 1.0f)) : 0.0f;
  }
  // Desacopla imediatamente; acopla gradualmente em ~1 segundo.
  if (desejado >= Alvo_Embreagem_SIM) Alvo_Embreagem_SIM = desejado;
  else Alvo_Embreagem_SIM = fmaxf(desejado, Alvo_Embreagem_SIM - 100.0f * dt);

  float erro = Alvo_Embreagem_SIM - Posicao_Embreagem_SIM;
  float incremento = Ki * dt * (erro + Erro_Anterior_Embreagem_SIM) * 0.5f;
  float base = Alvo_Embreagem_SIM * 2.55f;
  float tentativa = base + Kp * erro + Integral_Embreagem_SIM + incremento;
  if ((tentativa >= 0 && tentativa <= 255) ||
      (tentativa > 255 && incremento < 0) ||
      (tentativa < 0 && incremento > 0)) {
    Integral_Embreagem_SIM = constrain(Integral_Embreagem_SIM + incremento, -255.0f, 255.0f);
  }
  Erro_Anterior_Embreagem_SIM = erro;
  PWM_Embreagem_SIM = Arredondar(constrain(base + Kp * erro + Integral_Embreagem_SIM, 0.0f, 255.0f));
  ledcWrite(Canal_Embreagem_SIM, PWM_Embreagem_SIM);
}

void Mostrar_Status_Modo() {
  Serial.printf("MODO=%c | marcha=%c | calibrado=%d | v_SIM=%.1f km/h | perfil=%.1f/17.2 s | emb_SIM=%.0f%% desacoplada PWM=%d\n",
    Modo_D ? 'D' : 'M', Marcha_Atual, Calibrado ? 1 : 0,
    Velocidade_SIM_kmh, Tempo_Conducao_D_ms / 1000.0f,
    Posicao_Embreagem_SIM, PWM_Embreagem_SIM);
}

void Parar_D_Por_Falha() {
  Modo_D = false;
  Troca_Em_D = false;
  Parar_Motores();
  Desacoplar_Embreagem_SIM();
  Calibrado = false;
  Marcha_Atual = '?';
  Serial.println("D INTERROMPIDO: posicao nao confirmada. Inspecione e calibre com C antes de reiniciar.");
}

// Correcao tambem entre comandos: a mola nao deve perder a canaleta engatada.
// A/B ficam desligados. PWM zero dentro da tolerancia; vigilancia limitada
// por desvio persistente ou acionamento ininterrupto (possivel bloqueio).
void Vigiar_Sustentacao_Rotacional() {
  if (!Sustentar_Rotacao_Engatada || Executando || Troca_Em_D) {
    Desvio_Sustentacao_Desde = PWM_Sustentacao_Desde = 0;
    return;
  }
  uint32_t agora = millis();
  bool fora = fabsf(Motor_Rotacao.pos - Motor_Rotacao.alvo) > Margem_Seguranca_Corredor;
  if (fora) {
    if (!Desvio_Sustentacao_Desde) Desvio_Sustentacao_Desde = agora;
  } else Desvio_Sustentacao_Desde = 0;
  if (Motor_Rotacao.pwmAplicado > 0) {
    if (!PWM_Sustentacao_Desde) PWM_Sustentacao_Desde = agora;
  } else PWM_Sustentacao_Desde = 0;
  if (!Verificar_Sensores() ||
      (Desvio_Sustentacao_Desde && agora - Desvio_Sustentacao_Desde > 400) ||
      (PWM_Sustentacao_Desde && agora - PWM_Sustentacao_Desde > Tempo_Sem_Progresso_ms)) {
    Serial.println("FALHA_SUSTENTACAO: sensor/corredor/acionamento continuo; recalibre com C.");
    Modo_D = Troca_Em_D = false;
    Parar_Motores(); Desacoplar_Embreagem_SIM();
    Calibrado = false; Marcha_Atual = '?';
  }
}

bool Trocar_Marcha_D(char destino) {
  Troca_Em_D = true;
  Desacoplar_Embreagem_SIM();
  Serial.printf("D | EMBREAGEM_SIM desacoplar | marcha atual=%c -> %c | v=%.1f km/h\n",
                Marcha_Atual, destino, Velocidade_SIM_kmh);
  // Cronometro de conducao sera pausado em toda esta funcao.
  bool ok = Esperar_Ativo(Tempo_Desacoplamento_SIM_ms);
  if (ok) ok = Posicao_Embreagem_SIM >= 97.0f;
  if (!ok && !Cancelado) Serial.println("FALHA: embreagem virtual nao atingiu desacoplamento.");
  if (ok) ok = Engatar_Marcha(destino); // mesma rotina revisada usada no manual
  Troca_Em_D = false;
  if (ok) {
    Serial.println("D | ENGATE_COMPATIVEL: acomodacao por 1 s (v simulada congelada).");
    ok = Esperar_Ativo(Tempo_Acomodacao_D_ms);
  }
  Ultimo_Tempo_D_ms = millis();
  if (!ok) { Parar_D_Por_Falha(); return false; }
  // Rotacao continua vigiada enquanto a marcha estiver selecionada.
  Mostrar_Status_Modo();
  return true;
}

void Iniciar_D() {
  if (!Calibrado || Cancelado) {
    Serial.println("D: calibre primeiro com C (ou recupere referencia apos parada).");
    return;
  }
  Modo_D = true;
  Troca_Em_D = false;
  Tempo_Conducao_D_ms = 0;
  Velocidade_SIM_kmh = Velocidade_Referencia_kmh = 0.0f;
  Perfil_D_Concluido = false;
  Desacoplar_Embreagem_SIM();
  Serial.println("D INICIADO | perfil: 0->210/8.4 s, 210->75/5.4 s, 75->160/3.4 s; tempo pausa nas trocas.");
  Serial.println("FAIXAS | sobe: 50/100/150 km/h | reduz: 40/90/140 km/h.");
  Trocar_Marcha_D('1');
  Ultimo_Tempo_D_ms = millis();
}

void Atualizar_D() {
  uint32_t agora = millis();
  if (!Modo_D) { Ultimo_Tempo_D_ms = agora; return; }
  uint32_t delta = agora - Ultimo_Tempo_D_ms;
  Ultimo_Tempo_D_ms = agora;
  // Protecao contra saltos no cronometro apos eventual operacao bloqueante.
  if (delta > 100UL) delta = 100UL;
  if (Tempo_Conducao_D_ms < Fim_Perfil_D_ms) {
    Tempo_Conducao_D_ms = min(Fim_Perfil_D_ms, (uint32_t)(Tempo_Conducao_D_ms + delta));
  }
  Velocidade_Referencia_kmh = Perfil_Velocidade_D(Tempo_Conducao_D_ms);
  Velocidade_SIM_kmh = Velocidade_Referencia_kmh; // entrada virtual, sem dinamica veicular medida
  char proxima = Selecionar_Marcha_D(Velocidade_SIM_kmh, Marcha_Atual);
  if (proxima != Marcha_Atual) {
    Trocar_Marcha_D(proxima);
    Ultimo_Tempo_D_ms = millis();
  }
  if (Modo_D && Tempo_Conducao_D_ms >= Fim_Perfil_D_ms && !Perfil_D_Concluido) {
    Perfil_D_Concluido = true;
    Serial.println("D | PERFIL CONCLUIDO: mantendo 160 km/h simulados. Use M ou 0 para sair.");
    Mostrar_Status_Modo();
  }
}

void setup() {
  Serial.setTxBufferSize(1024); // espaco para linhas completas, antes de begin
  Serial.begin(Baud_Serial);
  analogReadResolution(12);
  Motor *motores[] = {&Motor_A, &Motor_B, &Motor_Rotacao};
  for (int i = 0; i < 3; ++i) {
    Motor &m = *motores[i];
    pinMode(m.in1, OUTPUT); pinMode(m.in2, OUTPUT);
    digitalWrite(m.in1, LOW); digitalWrite(m.in2, LOW);
    pinMode(m.adcPin, INPUT);
    ledcSetup(m.canal, Frequencia_PWM, 8);
    ledcAttachPin(m.pwmPin, m.canal);
    m.pwmAplicado = 0;
  }
  // Emblema SIMULADO: sem sensor. GPIO23 somente PWM de referencia.
  ledcSetup(Canal_Embreagem_SIM, Frequencia_PWM, 8);
  ledcAttachPin(Pino_Embreagem_SIM, Canal_Embreagem_SIM);
  Desacoplar_Embreagem_SIM();
  delay(500);
  Ler_Media_Inicial();
  Parar_Motores();
  Ultimo_Tempo_D_ms = millis();
  Serial.println("VW014 - REV2 | 4 POSICOES | ROT75 | PWM240 | T2 100Hz 460800baud | C=calibrar M=manual D=auto 1/2/3/4/R/N P=status 0=parar");
  Serial.println("M: comandos individuais; D: 0->210->75->160 km/h SIMULADOS, com pausas nas trocas.");
  Serial.println("FAIXA ENGATE: ambos >=55%, media >=65%, janela estavel + acomodacao.");
}

void loop() {
  Transmitir_Telemetria();
  // A/B desligados entre comandos; rotacao corrige o corredor engatado.
  Atualizar_Controle();
  Vigiar_Sustentacao_Rotacional();
  Atualizar_Embreagem_SIM();

  if (Serial.available()) {
    char tecla = Serial.read();
    if (tecla >= 'a' && tecla <= 'z') tecla -= ('a' - 'A');
    if (tecla != '\n' && tecla != '\r') {
      if (tecla == '0' || tecla == ' ') {
        Modo_D = false;
        Troca_Em_D = false;
        Cancelado = true;
        Parar_Motores();
        Desacoplar_Embreagem_SIM();
        Marcha_Atual = '?';
        Serial.println("PARADA: motores desligados; confira mecanismo e calibre se necessario.");
      } else if (tecla == 'P' || tecla == '5') {
        Ler_Media_Inicial();
        Mostrar_Posicao();
        Mostrar_Status_Modo();
        Serial.printf("ROT34=%d ROT12=%d ROT_RE=%d NEUTRO=%d/%d\n",
          Rotacao_34, Alvo_Rotacao_12, Alvo_Rotacao_Re, Neutro_A, Neutro_B);
      } else if (tecla == 'C') {
        Modo_D = false;
        Troca_Em_D = false;
        Desacoplar_Embreagem_SIM();
        Calibracao(); // calibra 3/4 e depois 1/2 a 75%
        Ultimo_Tempo_D_ms = millis();
      } else if (tecla == 'M') {
        Modo_D = false;
        Troca_Em_D = false;
        Velocidade_SIM_kmh = Velocidade_Referencia_kmh = 0.0f;
        Tempo_Conducao_D_ms = 0;
        Desacoplar_Embreagem_SIM();
        Serial.println("MODO MANUAL: 1/2/3/4/R/N = selecionar marcha; D = automatico.");
      } else if (tecla == 'D') {
        if (Modo_D) Serial.println("D ja esta ativo. Pressione M antes de reiniciar.");
        else Iniciar_D();
      } else if (tecla == 'N' || tecla == 'R' ||
                 (tecla >= '1' && tecla <= '4')) {
        if (Modo_D) {
          Serial.println("D ativo: use M para selecionar marchas manualmente.");
        } else {
          if (tecla == 'N') Colocar_Neutro();
          else Engatar_Marcha(tecla); // alvos individuais, compartilhados por M e D
          Ultimo_Tempo_D_ms = millis();
        }
      }
    }
  }
  Atualizar_D();
  delayMicroseconds(100);
}
