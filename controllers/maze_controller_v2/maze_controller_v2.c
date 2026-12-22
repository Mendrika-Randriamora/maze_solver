// Maze solver - machine a etats, 8 capteurs IR, ligne noire sur sol blanc
// Dossier : controllers/maze_solver/maze_solver.c

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/distance_sensor.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define NB 8

// ================= PID : parametres INCHANGES =================
#define V_BASE 25.0   // rad/s sur chaque roue
#define KP     4.0
#define KI     0.2
#define KD     0.5
#define I_MAX  15.0

// ================= Speed run : vitesse variable =================
#define V_SPRINT  45.0   // rad/s en longue ligne droite (limite par le moteur)
#define ACCEL     0.30   // m/s^2 : acceleration et freinage
#define MARGE_FREIN 0.05 // fin du freinage avant le noeud a tourner (m)
#define SEUIL_LIGNE 0.3

// ================= Geometrie du robot (metres) =================
#define RAYON_ROUE        0.0105   // rayon des roues
#define ECART_ROUES       0.146    // distance entre les centres des deux roues
#define DIST_BARRE_ESSIEU 0.1025   // de l'axe des roues a la barre de capteurs
#define LARGEUR_LIGNE     0.028    // largeur de la ligne

// ================= Labyrinthe =================
#define SEUIL_NOIR    0.5
#define D_CHECK       0.036
#define R_ARC         0.08
#define V_PROP        10.0
#define D_PROP        0.06
#define V_ROT         6.0
#define D_IMPASSE     0.02
#define D_VERROU      0.02
#define ANGLE_MIN_ARC 1.45
#define ANGLE_MIN_U   3.09
#define T_MAX_VIRAGE  15.0
#define MAX_DECISIONS 256
#define T_PAUSE_LSRB  10.0

// Calibration
#define T_CALIB_DEBUT 0.3
#define T_CALIB_FIN   0.5
#define MULT_PAS      2

static double borne(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// ---------- PID ----------
static double integ = 0, prec = 0, deriv = 0;

static void pid_reset(void) { integ = 0; prec = 0; deriv = 0; }

static void pid_step(double pos, double dt, double base, double *vg, double *vd) {
  integ = borne(integ + pos * dt, -I_MAX, I_MAX);
  double d_brut = (pos - prec) / dt;
  deriv = 0.8 * deriv + 0.2 * d_brut;
  prec = pos;
  double corr = KP * pos + KI * integ + KD * deriv;
  double v_ligne = base * (1.0 - 0.4 * fabs(borne(pos, -3.5, 3.5)) / 3.5);
  *vg = v_ligne + corr;
  *vd = v_ligne - corr;
}

static double position(const double *w, int *visible) {
  double s = 0, sx = 0;
  for (int i = 2; i <= 5; i++) { s += w[i]; sx += w[i] * (i - 3.5); }
  if (s >= SEUIL_LIGNE) { *visible = 1; return sx / s; }
  s = 0; sx = 0;
  for (int i = 0; i < NB; i++) { s += w[i]; sx += w[i] * (i - 3.5); }
  if (s >= SEUIL_LIGNE) { *visible = 1; return sx / s; }
  *visible = 0;
  return 0;
}

// ================= Graphe metrique + exploration + Dijkstra =================
#define MAX_NOEUDS 256
#define TOL_NOEUD  0.10   // deux noeuds a moins de 10 cm = le meme
#define MARGE_GAIN 0.15   // gain minimal (m) qui justifie une exploration
#define EXPLORATION_COMPLETE 1  // 1 = visiter TOUTES les sorties avant le speed run
#define INF 1e9

typedef enum { AVANCER, DETECTER, TOURNER, DEMI_TOUR_BUT } Etat;
typedef enum { MODE_DRY_RUN, MODE_PAUSE_5S, MODE_SPEED_RUN, MODE_CENTRAGE, MODE_TERMINE } Mode;
typedef enum { NORD = 0, EST = 1, SUD = 2, OUEST = 3 } Dir;

typedef struct {
  double x, y;
  int sorties;      // bit d = une ligne part dans la direction d
  int voisin[4];    // -1 = sortie pas encore exploree
  double lg[4];
  unsigned char rate[4];   // nb de fois ou la sortie n'a pas ete revue
} Noeud;

static const int DX[4] = {0, 1, 0, -1}, DY[4] = {1, 0, -1, 0};
static Noeud N[MAX_NOEUDS];
static int nb_n = 0, courant = 0, but = -1;
static Dir dir_courante = NORD;
static double odo_ref = 0;
static char plan[MAX_DECISIONS + 1];
static int n_plan = 0, i_plan = 0;
static double lg_seg[MAX_NOEUDS];   // lg_seg[j] = segment qui mene a la decision j
static double t_estime = 0;

static int creer_noeud(double x, double y) {
  if (nb_n >= MAX_NOEUDS) return MAX_NOEUDS - 1;
  N[nb_n] = (Noeud){x, y, 0, {-1, -1, -1, -1}, {0, 0, 0, 0}, {0, 0, 0, 0}};
  return nb_n++;
}

static void graphe_init(void) {
  nb_n = 0; but = -1; dir_courante = NORD;
  courant = creer_noeud(0, 0);      // noeud 0 = depart
  N[0].sorties = 1 << NORD;
}

// Le robot vient d'atteindre un noeud : met a jour le graphe et 'courant'
static void arriver(double odo) {
  double L = odo - odo_ref;
  odo_ref = odo;
  int u = courant, d = dir_courante, v = N[u].voisin[d];
  if (v < 0) {
    int retour = (d + 2) % 4;
    double x = N[u].x + DX[d] * L, y = N[u].y + DY[d] * L, mieux = TOL_NOEUD;
    for (int i = 0; i < nb_n; i++) {
      double e = hypot(x - N[i].x, y - N[i].y);
      if (i != u && e < mieux && N[i].voisin[retour] < 0) { mieux = e; v = i; }
    }
    if (v < 0) v = creer_noeud(x, y);
    N[u].voisin[d] = v;      N[u].lg[d] = L;
    N[v].voisin[retour] = u; N[v].lg[retour] = L;
    N[v].sorties |= 1 << retour;
  }
  courant = v;
}

static void dijkstra(int src, double *dist, int *pred) {
  int fait[MAX_NOEUDS] = {0};
  for (int i = 0; i < nb_n; i++) { dist[i] = INF; pred[i] = -1; }
  dist[src] = 0;
  for (;;) {
    int u = -1;
    for (int i = 0; i < nb_n; i++)
      if (!fait[i] && dist[i] < INF && (u < 0 || dist[i] < dist[u])) u = i;
    if (u < 0) return;
    fait[u] = 1;
    if (u == but && u != src) continue;  // on ne traverse pas l'arrivee
    for (int d = 0; d < 4; d++) {
      int v = N[u].voisin[d];
      if (v >= 0 && dist[u] + N[u].lg[d] < dist[v]) { dist[v] = dist[u] + N[u].lg[d]; pred[v] = u; }
    }
  }
}

static int dir_vers(int u, int v) {
  int best = -1;
  for (int d = 0; d < 4; d++)
    if (N[u].voisin[d] == v && (best < 0 || N[u].lg[d] < N[u].lg[best])) best = d;
  return best;
}

static char delta(int de, int vers) { return "FRUL"[(vers - de + 4) % 4]; }

// Direction absolue a prendre pour continuer d'explorer ; -1 = exploration finie
static int prochaine_direction(void) {
  static double d0[MAX_NOEUDS], dc[MAX_NOEUDS];
  static int p0[MAX_NOEUDS], pc[MAX_NOEUDS];
  dijkstra(0, d0, p0);
  dijkstra(courant, dc, pc);
  // preference locale : gauche, devant, droite, demi-tour
  const int ordre[4] = {3, 0, 1, 2};
  int cible = -1, sortie = -1;
  for (int i = 0; i < nb_n; i++) {
    for (int k = 0; k < 4; k++) {
      int d = (dir_courante + ordre[k]) % 4;
      if (!(N[i].sorties & (1 << d)) || N[i].voisin[d] >= 0) continue;
      if (!EXPLORATION_COMPLETE && but >= 0) {  // meilleur cas d'un chemin passant par cette sortie
        double borne_inf = d0[i] + fabs(N[i].x - N[but].x) + fabs(N[i].y - N[but].y);
        if (borne_inf >= d0[but] - MARGE_GAIN) continue;
      }
      if (dc[i] >= INF) continue;
      if (cible < 0 || dc[i] < dc[cible]) { cible = i; sortie = d; }
    }
  }
  if (cible < 0) return -1;
  if (cible == courant) return sortie;
  int v = cible;
  while (pc[v] != courant && pc[v] >= 0) v = pc[v];
  return dir_vers(courant, v);
}

// Noeud detecte pendant l'exploration ; renvoie la decision, ou 0 si terminee
static char explorer(double odo, int g, int f, int dr) {
  arriver(odo);
  if (g)  N[courant].sorties |= 1 << ((dir_courante + 3) % 4);
  if (f)  N[courant].sorties |= 1 << dir_courante;
  if (dr) N[courant].sorties |= 1 << ((dir_courante + 1) % 4);
  int vues = 1 << ((dir_courante + 2) % 4);   // derriere : toujours possible
  if (g)  vues |= 1 << ((dir_courante + 3) % 4);
  if (f)  vues |= 1 << dir_courante;
  if (dr) vues |= 1 << ((dir_courante + 1) % 4);
  int cachees = 0;   // sorties mises de cote pour cette decision seulement
  int d = prochaine_direction();
  while (d >= 0 && !(vues & (1 << d)) && N[courant].voisin[d] < 0) {
    if (++N[courant].rate[d] < 2) cachees |= 1 << d;   // on reviendra verifier
    else printf("Sortie fantome oubliee au noeud %d.\n", courant);
    N[courant].sorties &= ~(1 << d);
    d = prochaine_direction();
  }
  N[courant].sorties |= cachees;
  if (d < 0) return 0;
  char dec = delta(dir_courante, d);
  dir_courante = (Dir)d;
  return dec;
}

// On a continue tout droit mais il n'y a pas de ligne : rester sur ce noeud
static char pas_de_ligne_devant(void) {
  if (N[courant].voisin[dir_courante] < 0) N[courant].sorties &= ~(1 << dir_courante);
  int d = prochaine_direction();
  if (d < 0) return 0;
  char dec = delta(dir_courante, d);
  dir_courante = (Dir)d;
  return dec;
}

// Arrivee detectee pendant l'exploration ; renvoie 1 s'il reste a explorer
static int atteindre_but(double odo) {
  arriver(odo);
  but = courant;
  dir_courante = (Dir)((dir_courante + 2) % 4);  // on repartira en arriere
  return prochaine_direction() >= 0;
}

// Temps perdu par un virage (s) : avance + pivot
static double cout_virage(int de, int vers) {
  if (de == vers) return 0;
  double angle = ((vers - de + 4) % 4 == 2) ? M_PI : M_PI / 2;
  return D_PROP / (RAYON_ROUE * V_PROP) + (ECART_ROUES / 2) * angle / (RAYON_ROUE * V_ROT);
}

// Dijkstra en TEMPS sur les etats (noeud, cap). Renvoie la longueur du trajet (m)
static double calculer_plan(void) {
  static double t[MAX_NOEUDS * 4];
  static int pred[MAX_NOEUDS * 4], fait[MAX_NOEUDS * 4], chemin[MAX_NOEUDS * 4];
  n_plan = 0; i_plan = 0; plan[0] = '\0';
  if (but < 0) return -1;
  for (int e = 0; e < nb_n * 4; e++) { t[e] = INF; pred[e] = -1; fait[e] = 0; }
  t[0 * 4 + NORD] = 0;
  int fin = -1;
  for (;;) {
    int e = -1;
    for (int i = 0; i < nb_n * 4; i++)
      if (!fait[i] && t[i] < INF && (e < 0 || t[i] < t[e])) e = i;
    if (e < 0) break;
    fait[e] = 1;
    int u = e / 4, h = e % 4;
    if (u == but) { fin = e; break; }
    for (int d = 0; d < 4; d++) {
      int v = N[u].voisin[d];
      if (v < 0) continue;
      double c = t[e] + cout_virage(h, d) + N[u].lg[d] / (RAYON_ROUE * V_BASE);
      int f = v * 4 + d;
      if (c < t[f]) { t[f] = c; pred[f] = e; }
    }
  }
  if (fin < 0) return -1;
  t_estime = t[fin];
  int n = 0;
  for (int e = fin; e >= 0; e = pred[e]) chemin[n++] = e;
  double total = 0;
  for (int i = n - 1; i > 0; i--) {
    int u = chemin[i] / 4, d = chemin[i - 1] % 4, j = n - 1 - i;
    lg_seg[j] = N[u].lg[d];
    total += lg_seg[j];
    if (j > 0) plan[n_plan++] = delta(chemin[i] % 4, d);
  }
  plan[n_plan] = '\0';
  return total;
}

// Distance entre le dernier noeud et le prochain virage (ou l'arrivee)
static double ligne_droite(int k) {
  double d = lg_seg[k];
  while (k < n_plan && plan[k] == 'F') d += lg_seg[++k];
  return d;
}

// Vitesse permise pour pouvoir redescendre a V_BASE avant le virage
static double vitesse_freinage(double reste, double v_max) {
  double v_fin = RAYON_ROUE * V_BASE;
  double d = reste > MARGE_FREIN ? reste - MARGE_FREIN : 0;
  double v = sqrt(v_fin * v_fin + 2 * ACCEL * d) / RAYON_ROUE;
  return v < v_max ? v : v_max;
}

#define D_BUT 0.17   // avance dans le carre d'arrivee avant le demi-tour

// Arrivee = les 8 capteurs noirs sur une vraie distance (une ligne croisee
// ne fait que 2.8 cm, le carre fait environ 30 cm)
#define D_ARRIVEE 0.05
#define D_CENTRE  0.18   // avance en plus a la fin du speed run (m)

int main() {
  wb_robot_init();
  const int pas_base = (int)wb_robot_get_basic_time_step();
  const int pas = pas_base * MULT_PAS;
  const double dt = pas / 1000.0;

  WbDeviceTag roue_g = wb_robot_get_device("wheel_l");
  WbDeviceTag roue_d = wb_robot_get_device("wheel_r");
  wb_motor_set_position(roue_g, INFINITY);
  wb_motor_set_position(roue_d, INFINITY);
  wb_motor_set_velocity(roue_g, 0.0);
  wb_motor_set_velocity(roue_d, 0.0);
  const double vmax = wb_motor_get_max_velocity(roue_g);
  // sprint limite par le moteur et par le pas de simulation (1/4 de ligne par pas)
  double v_sprint = borne(V_SPRINT, 0, 0.9 * vmax);
  v_sprint = borne(v_sprint, 0, (LARGEUR_LIGNE / 4) / (RAYON_ROUE * dt));
  if (v_sprint < V_BASE) v_sprint = V_BASE;
  double v_cons = V_BASE, odo_noeud = 0;
  printf("vmax moteur=%.1f rad/s, sprint=%.1f rad/s\n", vmax, v_sprint);

  WbDeviceTag cg = wb_robot_get_device("wheel_l_sensor");
  WbDeviceTag cd = wb_robot_get_device("wheel_r_sensor");
  wb_position_sensor_enable(cg, pas);
  wb_position_sensor_enable(cd, pas);

  WbDeviceTag s[NB];
  char nom[8];
  for (int i = 0; i < NB; i++) {
    snprintf(nom, sizeof(nom), "s%d", i);
    s[i] = wb_robot_get_device(nom);
    wb_distance_sensor_enable(s[i], pas);
  }

  double d_avance = DIST_BARRE_ESSIEU + LARGEUR_LIGNE / 2.0 - R_ARC;
  if (d_avance < D_CHECK) d_avance = D_CHECK;

  graphe_init();

  double blanc = 0, noir = 0;
  int n_calib = 0, calibre = 0;
  double temps = 0;

  Mode mode = MODE_DRY_RUN;
  double t_debut_dry = 0, t_dry = 0, t_pause_debut = 0, t_debut_speed = 0;
  int n_dec = 0, sortie_but = 0, apres_F = 0;
  double noir_odo0 = -1;   // debut de la zone entierement noire

  Etat etat = AVANCER;
  double verrou = 0, perdu_odo0 = -1, det_odo0 = 0;
  int f_gauche = 0, f_droite = 0, decide = 0;
  char dec = 0, virage = 0;
  int quitte = 0, propulsion_faite = 0;
  double prop_odo0 = 0, virage_t0 = 0, virage_cap0 = 0, but_odo0 = 0;

  while (wb_robot_step(pas) != -1) {
    temps += dt;
    double v[NB];
    for (int i = 0; i < NB; i++) v[i] = wb_distance_sensor_get_value(s[i]);
    double pg = wb_position_sensor_get_value(cg), pd = wb_position_sensor_get_value(cd);
    double odo = RAYON_ROUE * (pg + pd) / 2.0;
    double cap = RAYON_ROUE * (pd - pg) / ECART_ROUES;

    if (!calibre) {
      if (temps >= T_CALIB_DEBUT && temps < T_CALIB_FIN) {
        noir  += 0.5 * (v[3] + v[4]);
        blanc += 0.5 * (v[0] + v[7]);
        n_calib++;
      }
      if (temps >= T_CALIB_FIN) {
        noir /= n_calib; blanc /= n_calib; calibre = 1;
        t_debut_dry = temps; odo_ref = odo;
        printf("Calibration : noir=%.0f blanc=%.0f\n", noir, blanc);
      }
      continue;
    }
    if (fabs(blanc - noir) < 20.0) continue;

    double w[NB];
    int actifs = 0;
    for (int i = 0; i < NB; i++) {
      w[i] = borne((blanc - v[i]) / (blanc - noir), 0.0, 1.0);
      if (w[i] > SEUIL_NOIR) actifs++;
    }
    if (actifs < NB) noir_odo0 = -1;
    else if (noir_odo0 < 0) noir_odo0 = odo;

    double vg = 0, vd = 0;
    int visible;
    double pos = position(w, &visible);
    int fin_explo = 0, arrivee = 0;

    if (mode == MODE_PAUSE_5S || mode == MODE_TERMINE) {
      wb_motor_set_velocity(roue_g, 0.0);
      wb_motor_set_velocity(roue_d, 0.0);
      if (mode == MODE_PAUSE_5S && temps - t_pause_debut >= T_PAUSE_LSRB) {
        mode = MODE_SPEED_RUN; etat = AVANCER;
        dir_courante = NORD; i_plan = 0;
        noir_odo0 = -1; pid_reset();
        verrou = odo; perdu_odo0 = -1;
        t_debut_speed = temps;
        v_cons = V_BASE; odo_noeud = odo;
        printf("Demarrage SPEED RUN a t=%.1f s\n", temps);
      }
      continue;
    }

    if (mode == MODE_CENTRAGE) {   // finir au milieu du carre puis s'arreter
      double vc = odo - but_odo0 < D_ARRIVEE + D_CENTRE ? V_PROP : 0.0;
      wb_motor_set_velocity(roue_g, vc);
      wb_motor_set_velocity(roue_d, vc);
      if (vc == 0.0) mode = MODE_TERMINE;
      continue;
    }

    // vitesse de consigne : constante en exploration, variable au speed run
    if (mode == MODE_SPEED_RUN && (etat == AVANCER || etat == DETECTER)) {
      double reste = ligne_droite(i_plan) - (odo - odo_noeud);
      double cible = vitesse_freinage(reste, v_sprint);
      double monte = v_cons + ACCEL / RAYON_ROUE * dt;
      v_cons = cible < monte ? cible : monte;
    } else {
      v_cons = V_BASE;
    }

    switch (etat) {
    case AVANCER: {
      if (sortie_but) {   // on quitte le carre : aucune detection tant qu'il est vu
        if (actifs <= 4 && !(w[0] > SEUIL_NOIR && w[1] > SEUIL_NOIR)
                        && !(w[6] > SEUIL_NOIR && w[7] > SEUIL_NOIR)) sortie_but = 0;
        pid_step(pos, dt, v_cons, &vg, &vd);
        break;
      }
      int gauche = (w[0] > SEUIL_NOIR && w[1] > SEUIL_NOIR);
      int droite = (w[6] > SEUIL_NOIR && w[7] > SEUIL_NOIR);
      if (odo >= verrou && (gauche || droite)) {
        etat = DETECTER;
        det_odo0 = odo; f_gauche = gauche; f_droite = droite; decide = 0; dec = 0;
        vg = vd = v_cons;
        perdu_odo0 = -1;
      } else if (!visible) {
        if (perdu_odo0 < 0) perdu_odo0 = odo;
        if (odo - perdu_odo0 >= D_IMPASSE) {
          if (mode == MODE_DRY_RUN && apres_F && odo - det_odo0 < 0.10) {
            // ce n'etait pas une impasse : tourner depuis l'intersection
            apres_F = 0;
            dec = pas_de_ligne_devant();
            if (!dec) { fin_explo = 1; break; }
            printf("Pas de ligne devant au noeud %d -> %c\n", courant, dec);
            etat = DETECTER; decide = 1; perdu_odo0 = -1;
            break;
          }
          if (mode == MODE_DRY_RUN) {
            Dir h = dir_courante;
            dec = explorer(odo, 0, 0, 0);
            if (!dec) { fin_explo = 1; break; }
            dir_courante = (Dir)((h + 2) % 4);   // impasse = toujours un demi-tour
            printf("[EXPLO t=%6.1fs] impasse -> U\n", temps);
          }
          virage = 'U'; quitte = 0; propulsion_faite = 0; prop_odo0 = odo;
          virage_t0 = temps; virage_cap0 = cap; etat = TOURNER;
          perdu_odo0 = -1;
        } else {
          vg = vd = 0.5 * v_cons;
        }
      } else {
        perdu_odo0 = -1;
        pid_step(pos, dt, v_cons, &vg, &vd);
      }
      break;
    }

    case DETECTER: {
      if (w[0] > SEUIL_NOIR && w[1] > SEUIL_NOIR) f_gauche = 1;
      if (w[6] > SEUIL_NOIR && w[7] > SEUIL_NOIR) f_droite = 1;
      double d = odo - det_odo0;

      vg = vd = v_cons;   // tout droit : le PID tournerait vers la branche

      if (!decide && d >= D_CHECK && actifs < NB) {  // tout noir : attendre
        int devant = (w[3] > SEUIL_NOIR || w[4] > SEUIL_NOIR);
        if (mode == MODE_DRY_RUN) {
          dec = explorer(det_odo0, f_gauche, devant, f_droite);
          if (!dec) { fin_explo = 1; break; }
          printf("[EXPLO t=%6.1fs] noeud %2d (%.2f,%.2f) -> %c\n",
                 temps, courant, N[courant].x, N[courant].y, dec);
        } else {
          dec = i_plan < n_plan ? plan[i_plan++] : 'F';
          odo_noeud = det_odo0;
          if ((dec == 'L' && !f_gauche) || (dec == 'F' && !devant) || (dec == 'R' && !f_droite))
            printf("ATTENTION : plan '%c' impossible (decision %d).\n", dec, i_plan);
          printf("[SPEED RUN t=%6.1fs] dec -> %c\n", temps, dec);
        }
        n_dec++;
        decide = 1;
        apres_F = (dec == 'F');
        if (dec == 'F') { etat = AVANCER; verrou = odo + D_VERROU; }
      }
      if (etat == DETECTER && decide && d >= d_avance) {
        virage = dec; quitte = 0; propulsion_faite = 0; prop_odo0 = odo;
        virage_t0 = temps; virage_cap0 = cap; etat = TOURNER;
      }
      break;
    }

    case TOURNER: {
      if (!propulsion_faite) {
        vg = vd = V_PROP;
        if (odo - prop_odo0 >= D_PROP) { propulsion_faite = 1; virage_cap0 = cap; quitte = 0; }
      } else {
        if (virage == 'L' || virage == 'U') { vg = -V_ROT; vd = V_ROT; }
        else                                { vg = V_ROT;  vd = -V_ROT; }
      }
      int vide   = (w[3] < SEUIL_LIGNE && w[4] < SEUIL_LIGNE);
      int centre = (w[3] > SEUIL_NOIR  && w[4] > SEUIL_NOIR);
      double angle = fabs(cap - virage_cap0);
      double angle_min = (virage == 'U') ? ANGLE_MIN_U : ANGLE_MIN_ARC;
      if (propulsion_faite) {
        if (!quitte) { if (vide) quitte = 1; }
        else if (centre && angle >= angle_min) {
          int quarts = (int)lround(angle / (M_PI / 2));
          int attendu = (virage == 'U') ? 2 : 1;
          if (mode == MODE_DRY_RUN && quarts != attendu) {
            // la branche demandee n'existait pas : recaler le cap sur la realite
            int ecart = (quarts - attendu) * (virage == 'R' ? 1 : -1);
            printf("ATTENTION : virage '%c' de %d quarts, cap recale.\n", virage, quarts);
            if (N[courant].voisin[dir_courante] < 0) N[courant].sorties &= ~(1 << dir_courante);
            dir_courante = (Dir)((dir_courante + ecart + 8) % 4);
          }
          etat = AVANCER; perdu_odo0 = -1;
          verrou = (virage == 'U') ? odo : odo + D_VERROU;
          pid_reset(); vg = vd = 0;
        }
      }
      if (temps - virage_t0 > T_MAX_VIRAGE) {
        printf("ATTENTION : virage '%c' trop long, abandon.\n", virage);
        etat = AVANCER; verrou = odo + D_VERROU; pid_reset();
      }
      break;
    }

    case DEMI_TOUR_BUT: {   // avancer dans le carre, puis pivoter de 180 degres
      if (!propulsion_faite) {
        vg = vd = V_PROP;
        if (odo - but_odo0 >= D_BUT) { propulsion_faite = 1; virage_cap0 = cap; virage_t0 = temps; }
      } else {
        vg = -V_ROT; vd = V_ROT;
        double angle = fabs(cap - virage_cap0);
        if ((angle >= 3.0 && (w[3] > SEUIL_NOIR || w[4] > SEUIL_NOIR)) || angle >= 3.5) {
          etat = AVANCER; verrou = odo; perdu_odo0 = -1; noir_odo0 = -1; sortie_but = 1;
          pid_reset(); vg = vd = 0;
        }
      }
      break;
    }
    }

    if ((etat == AVANCER || etat == DETECTER) && !sortie_but
        && noir_odo0 >= 0 && odo - noir_odo0 >= D_ARRIVEE) arrivee = 1;

    if (arrivee) {
      if (mode == MODE_SPEED_RUN) {
        printf("ARRIVEE SPEED RUN a t=%.1f s (temps de course : %.2f s, exploration : %.2f s).\n",
               temps, temps - t_debut_speed, t_dry);
        mode = MODE_CENTRAGE; but_odo0 = noir_odo0;
        continue;
      }
      printf("ARRIVEE trouvee a t=%.1f s\n", temps);
      if (atteindre_but(noir_odo0)) {
        printf("Un chemin plus court est possible : exploration.\n");
        etat = DEMI_TOUR_BUT; propulsion_faite = 0; but_odo0 = noir_odo0;
        continue;
      }
      fin_explo = 1;
    }

    if (fin_explo) {
      t_dry = temps - t_debut_dry;
      double lg = calculer_plan();
      if (lg < 0) { printf("Arrivee introuvable.\n"); mode = MODE_TERMINE; }
      else {
        printf("Exploration finie (%.2f s, %d decisions). Plus court : %.2f m, %d decisions : %s\n",
               t_dry, n_dec, lg, n_plan, plan);
        printf("Temps estime du speed run : %.1f s\n", t_estime);
        printf("Remets le robot au depart (%.1f s).\n", T_PAUSE_LSRB);
        mode = MODE_PAUSE_5S; t_pause_debut = temps;
      }
      wb_motor_set_velocity(roue_g, 0.0);
      wb_motor_set_velocity(roue_d, 0.0);
      continue;
    }

    wb_motor_set_velocity(roue_g, borne(vg, -vmax, vmax));
    wb_motor_set_velocity(roue_d, borne(vd, -vmax, vmax));
  }

  wb_robot_cleanup();
  return 0;
}