// Maze solver - machine a etats, 8 capteurs IR, ligne noire sur sol blanc
// Dossier : controllers/maze_solver/maze_solver.c
//
// Conventions (cf. le .wbt) :
//   - avant du robot = -x (cote barre de capteurs), vitesse positive = le robot avance
//   - s0 = capteur le plus a gauche ... s7 = le plus a droite
//   - echelle reelle : maillages en x0.001, ligne de 2,8 cm
//
// Modes :
//   DRY_RUN   : exploration (code actuel) + enregistrement des decisions
//   PAUSE_5S  : arrivee atteinte -> calcul LSRB, pause de 5 secondes, affichage temps dry run
//   SPEED_RUN : execution du chemin optimise LSRB a chaque intersection + chrono

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/distance_sensor.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define NB 8

// ================= PID : parametres INCHANGES =================
#define V_BASE 30.0   // rad/s sur chaque roue
#define KP     4.0
#define KI     0.2
#define KD     0.5
#define I_MAX  15.0
#define SEUIL_LIGNE 0.3

// ================= Geometrie du robot (metres) =================
// A verifier avec ton modele si tu le modifies.
#define RAYON_ROUE        0.0105   // rayon des roues
#define ECART_ROUES       0.146    // distance entre les centres des deux roues
#define DIST_BARRE_ESSIEU 0.1025   // de l'axe des roues a la barre de capteurs (nez raccourci)
#define LARGEUR_LIGNE     0.028    // largeur de la ligne

// ================= Labyrinthe =================
#define SEUIL_NOIR   0.5     // poids normalise a partir duquel un capteur "voit" la ligne
#define D_CHECK      0.036   // m : distance apres le debut du carrefour pour relever "devant"
#define R_ARC        0.08    // m : rayon de l'arc (centre de l'essieu). La barre se pose a R_ARC + DIST_BARRE_ESSIEU
                             //     du carrefour : les branches doivent etre plus longues que ca.
#define V_PROP       10.0    // rad/s : vitesse de propulsion avant rotation sur place
#define D_PROP       0.06    // m : distance de propulsion avant rotation sur place
#define V_ROT        6.0     // rad/s : vitesse des roues pour le demi-tour sur place
#define D_IMPASSE    0.02    // m : distance sans ligne avant de conclure a une impasse
#define D_VERROU     0.02    // m : distance apres une decision avant de re-armer la detection
#define ANGLE_MIN_ARC 1.45   // rad (83 deg) : angle mini avant d'accepter l'arret d'un virage en arc
#define ANGLE_MIN_U   3.09   // rad (177 deg) : idem pour le demi-tour (evite de s'arreter sur une ligne voisine)
#define T_MAX_VIRAGE 15.0    // s : securite
#define MAX_DECISIONS 256
#define T_PAUSE_LSRB 5.0     // s : attente avant le speed run

// Calibration : le robot demarre immobile, barre centree sur la ligne
#define T_CALIB_DEBUT 0.3
#define T_CALIB_FIN   0.5
#define MULT_PAS 2           // periode de controle = MULT_PAS x basicTimeStep

typedef enum { AVANCER, DETECTER, TOURNER, FIN } Etat;
typedef enum { MODE_DRY_RUN, MODE_PAUSE_5S, MODE_SPEED_RUN, MODE_TERMINE } Mode;

static double borne(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// ---------- PID ----------
static double integ = 0, prec = 0, deriv = 0;

static void pid_reset(void) { integ = 0; prec = 0; deriv = 0; }

static void pid_step(double pos, double dt, double *vg, double *vd) {
  integ = borne(integ + pos * dt, -I_MAX, I_MAX);
  double d_brut = (pos - prec) / dt;
  deriv = 0.8 * deriv + 0.2 * d_brut;
  prec = pos;
  double corr = KP * pos + KI * integ + KD * deriv;
  double v_ligne = V_BASE * (1.0 - 0.4 * fabs(borne(pos, -3.5, 3.5)) / 3.5);
  *vg = v_ligne + corr;      // ligne a droite (pos > 0) : roue gauche plus rapide
  *vd = v_ligne - corr;
}

// Position de la ligne a partir des 4 capteurs du milieu (s2..s5) ;
// si elle n'y est plus, repli sur les 8 capteurs. visible = 0 si aucune ligne.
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

// ---------- Tableau des decisions ----------
static char decisions[MAX_DECISIONS + 1];
static int n_dec = 0;

// ---------- Chemin optimise LSRB ----------
static char chemin_lsrb[MAX_DECISIONS + 1];
static int n_lsrb = 0;
static int idx_lsrb = 0;

static char regle_lsrb(char a, char b, char c) {
  if (a == 'L' && b == 'U' && c == 'R') return 'U';
  if (a == 'L' && b == 'U' && c == 'L') return 'F';
  if (a == 'F' && b == 'U' && c == 'L') return 'R';
  if (a == 'R' && b == 'U' && c == 'L') return 'U';
  if (a == 'R' && b == 'U' && c == 'L') return 'U';
  if (a == 'L' && b == 'U' && c == 'F') return 'R';
  if (a == 'F' && b == 'U' && c == 'F') return 'U';
  if (a == 'F' && b == 'U' && c == 'R') return 'L';
  if (a == 'R' && b == 'U' && c == 'R') return 'F';
  if (a == 'R' && b == 'U' && c == 'F') return 'L';
  return 0;
}

static void calculer_lsrb(void) {
  char buf[MAX_DECISIONS + 1];
  int len = n_dec;
  memcpy(buf, decisions, (size_t)len + 1);

  int modifie = 1;
  while (modifie) {
    modifie = 0;
    for (int i = 0; i + 2 < len; i++) {
      if (buf[i + 1] == 'U') {
        char remp = regle_lsrb(buf[i], buf[i + 1], buf[i + 2]);
        if (remp != 0) {
          buf[i] = remp;
          memmove(&buf[i + 1], &buf[i + 3], (size_t)(len - (i + 3) + 1));
          len -= 2;
          modifie = 1;
          break;
        }
      }
    }
  }
  memcpy(chemin_lsrb, buf, (size_t)len + 1);
  n_lsrb = len;
  idx_lsrb = 0;
}

static void enregistrer(char c, double t, Mode mode) {
  if (mode == MODE_DRY_RUN) {
    if (n_dec < MAX_DECISIONS) decisions[n_dec++] = c;
    decisions[n_dec] = '\0';
    printf("[DRY RUN t=%6.1fs] decision %2d : %c\n", t, n_dec, c);
  }
}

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

  // Distances caracteristiques (m)
  double d_avance = DIST_BARRE_ESSIEU + LARGEUR_LIGNE / 2.0 - R_ARC;  // avant de commencer l'arc
  if (d_avance < D_CHECK) d_avance = D_CHECK;
  const double ratio_arc = (R_ARC - ECART_ROUES / 2.0) / (R_ARC + ECART_ROUES / 2.0);
  (void)ratio_arc;

  double blanc = 0, noir = 0;
  int n_calib = 0, calibre = 0;
  double temps = 0;

  Mode mode = MODE_DRY_RUN;
  double t_debut_dry = 0.0;
  double t_fin_dry = 0.0;
  double t_pause_debut = 0.0;
  double t_debut_speed = 0.0;
  int lsrb_calcule = 0;
  int speed_affiche = 0;

  Etat etat = AVANCER;
  double verrou = 0;               // pas de detection avant cette distance (odometre)
  double perdu_odo0 = -1;          // debut de la perte de ligne
  // carrefour
  double det_odo0 = 0;
  int f_gauche = 0, f_droite = 0, decide = 0;
  char dec = 0;
  // virage
  char virage = 0;
  int quitte = 0;
  int propulsion_faite = 0;
  double prop_odo0 = 0;
  double virage_t0 = 0, virage_cap0 = 0;
  // arrivee
  double fin_odo0 = 0;
  int fin_avance_fait = 0;

  while (wb_robot_step(pas) != -1) {
    temps += dt;

    double v[NB];
    for (int i = 0; i < NB; i++) v[i] = wb_distance_sensor_get_value(s[i]);

    // ---------- Calibration (robot immobile) ----------
    if (!calibre) {
      if (temps >= T_CALIB_DEBUT && temps < T_CALIB_FIN) {
        noir  += 0.5 * (v[3] + v[4]);
        blanc += 0.5 * (v[0] + v[7]);
        n_calib++;
      }
      if (temps >= T_CALIB_FIN) {
        noir /= n_calib; blanc /= n_calib; calibre = 1;
        t_debut_dry = temps;
        printf("Calibration : noir=%.0f blanc=%.0f\n", noir, blanc);
        if (fabs(blanc - noir) < 20.0)
          printf("ATTENTION : les capteurs ne distinguent pas la ligne du sol (ecart %.0f).\n",
                 fabs(blanc - noir));
      }
      continue;
    }
    if (fabs(blanc - noir) < 20.0) continue;

    double w[NB];                    // 1 = noir (ligne), 0 = blanc
    for (int i = 0; i < NB; i++) w[i] = borne((blanc - v[i]) / (blanc - noir), 0.0, 1.0);

    double pg = wb_position_sensor_get_value(cg), pd = wb_position_sensor_get_value(cd);
    double odo = RAYON_ROUE * (pg + pd) / 2.0;                 // distance parcourue (m)
    double cap = RAYON_ROUE * (pd - pg) / ECART_ROUES;         // cap cumule (rad), > 0 = vers la gauche
    double vg = 0, vd = 0;
    int visible;
    double pos = position(w, &visible);

    // ---------- Pause 5s apres dry run + calcul LSRB ----------
    if (mode == MODE_PAUSE_5S) {
      wb_motor_set_velocity(roue_g, 0.0);
      wb_motor_set_velocity(roue_d, 0.0);
      if (!lsrb_calcule) {
        lsrb_calcule = 1;
        calculer_lsrb();
        printf("LSRB calcule (%d decisions) : %s\n", n_lsrb, chemin_lsrb);
        printf("Pause de %.1f s avant le speed run...\n", T_PAUSE_LSRB);
      }
      if (temps - t_pause_debut >= T_PAUSE_LSRB) {
        mode = MODE_SPEED_RUN;
        etat = AVANCER;
        pid_reset();
        verrou = odo;
        perdu_odo0 = -1;
        decide = 0;
        dec = 0;
        idx_lsrb = 0;
        t_debut_speed = temps;
        printf("Demarrage SPEED RUN a t=%.1f s\n", temps);
      }
      continue;
    }

    if (mode == MODE_TERMINE) {
      wb_motor_set_velocity(roue_g, 0.0);
      wb_motor_set_velocity(roue_d, 0.0);
      continue;
    }

    switch (etat) {

    // =========================== AVANCER ===========================
    case AVANCER: {
      int gauche = (w[0] > SEUIL_NOIR && w[1] > SEUIL_NOIR);
      int droite = (w[6] > SEUIL_NOIR && w[7] > SEUIL_NOIR);
      if (odo >= verrou && (gauche || droite)) {
        etat = DETECTER;
        det_odo0 = odo; f_gauche = gauche; f_droite = droite; decide = 0; dec = 0;
        vg = vd = V_BASE;
        perdu_odo0 = -1;
      } else if (!visible) {
        if (perdu_odo0 < 0) perdu_odo0 = odo;
        if (odo - perdu_odo0 >= D_IMPASSE) {          // fin de ligne : impasse
          enregistrer('U', temps, mode);
          virage = 'U'; quitte = 0; propulsion_faite = 0; prop_odo0 = odo; virage_t0 = temps; virage_cap0 = cap; etat = TOURNER;
          perdu_odo0 = -1;
        } else {
          vg = vd = 0.5 * V_BASE;                     // on continue tout droit un instant
        }
      } else {
        perdu_odo0 = -1;
        pid_step(pos, dt, &vg, &vd);
      }
      break;
    }

    // =========================== DETECTER ===========================
    case DETECTER: {
      if (w[0] > SEUIL_NOIR && w[1] > SEUIL_NOIR) f_gauche = 1;
      if (w[6] > SEUIL_NOIR && w[7] > SEUIL_NOIR) f_droite = 1;
      double d = odo - det_odo0;

      // on garde le cap : PID si la ligne centrale est la, sinon tout droit
      if (w[3] > SEUIL_NOIR || w[4] > SEUIL_NOIR) pid_step(pos, dt, &vg, &vd);
      else vg = vd = V_BASE;

      if (!decide && d >= D_CHECK) {
        int tout_noir = 1;
        for (int i = 0; i < NB; i++) if (w[i] <= SEUIL_NOIR) tout_noir = 0;
        if (tout_noir) {
          etat = FIN;
          fin_odo0 = odo;
          fin_avance_fait = 0;
          break;
        }

        int devant = (w[3] > SEUIL_NOIR || w[4] > SEUIL_NOIR);
        if (mode == MODE_SPEED_RUN) {
          if (idx_lsrb < n_lsrb) {
            dec = chemin_lsrb[idx_lsrb++];
            printf("[SPEED RUN t=%6.1fs] intersection %2d -> %c\n", temps, idx_lsrb, dec);
          } else {
            // Repli de securite si le nombre d'intersections depasse le chemin LSRB
            if (f_gauche)      dec = 'L';
            else if (devant)   dec = 'F';
            else if (f_droite) dec = 'R';
            else               dec = 'F';
            printf("[SPEED RUN t=%6.1fs] repli -> %c\n", temps, dec);
          }
        } else {
          if (f_gauche)       dec = 'L';          // priorite gauche
          else if (devant)    dec = 'F';
          else if (f_droite)  dec = 'R';
          else                dec = 'F';
          enregistrer(dec, temps, mode);
        }
        decide = 1;
        if (dec == 'F') { etat = AVANCER; verrou = odo + D_VERROU; }
      }
      if (etat == DETECTER && decide && d >= d_avance) {
        virage = dec; quitte = 0; propulsion_faite = 0; prop_odo0 = odo; virage_t0 = temps; virage_cap0 = cap; etat = TOURNER;
      }
      break;
    }

    // =========================== TOURNER ===========================
    case TOURNER: {
      if (!propulsion_faite) {
        // Phase propulsion : avance a vitesse definie sur D_PROP pour degager la ligne
        vg = vd = V_PROP;
        if (odo - prop_odo0 >= D_PROP) {
          propulsion_faite = 1;
          virage_cap0 = cap;
          quitte = 0;
        }
      } else {
        // Phase rotation sur place (comme le demi-tour 'U')
        if (virage == 'L' || virage == 'U') { vg = -V_ROT; vd = V_ROT; }
        else                                { vg = V_ROT;  vd = -V_ROT; }
      }

      int vide   = (w[3] < SEUIL_LIGNE && w[4] < SEUIL_LIGNE);
      int centre = (w[3] > SEUIL_NOIR  && w[4] > SEUIL_NOIR);
      double angle = fabs(cap - virage_cap0);
      double angle_min = (virage == 'U') ? ANGLE_MIN_U : ANGLE_MIN_ARC;
      if (propulsion_faite) {
        if (!quitte) { if (vide) quitte = 1; }          // d'abord quitter l'ancienne ligne
        else if (centre && angle >= angle_min) {        // ... puis s'arreter sur la nouvelle
          etat = AVANCER; perdu_odo0 = -1;
          // apres un demi-tour la barre peut finir sur le carrefour voisin : on veut le voir
          verrou = (virage == 'U') ? odo : odo + D_VERROU;
          pid_reset();
          vg = vd = 0;
        }
      }
      if (temps - virage_t0 > T_MAX_VIRAGE) {
        printf("ATTENTION : virage '%c' trop long, abandon.\n", virage);
        etat = AVANCER; verrou = odo + D_VERROU; pid_reset();
      }
      break;
    }

    // =========================== FIN ===========================
    case FIN:
      break;
    }

    if (etat == FIN) {
      if (!fin_avance_fait) {
        if (odo - fin_odo0 < D_PROP) {
          wb_motor_set_velocity(roue_g, borne(V_PROP, -vmax, vmax));
          wb_motor_set_velocity(roue_d, borne(V_PROP, -vmax, vmax));
          continue;
        }
        fin_avance_fait = 1;
      }
      wb_motor_set_velocity(roue_g, 0.0);
      wb_motor_set_velocity(roue_d, 0.0);

      if (mode == MODE_DRY_RUN) {
        t_fin_dry = temps;
        printf("ARRIVEE DRY RUN a t=%.1f s (temps de course : %.2f s). %d decisions :\n%s\n",
               temps, t_fin_dry - t_debut_dry, n_dec, decisions);
        for (int i = 0; i < n_dec; i++) printf("%c%s", decisions[i], i + 1 < n_dec ? " " : "\n");
        mode = MODE_PAUSE_5S;
        t_pause_debut = temps;
      } else if (mode == MODE_SPEED_RUN && !speed_affiche) {
        speed_affiche = 1;
        printf("ARRIVEE SPEED RUN a t=%.1f s (temps de course : %.2f s, dry run : %.2f s).\n",
               temps, temps - t_debut_speed, t_fin_dry - t_debut_dry);
        mode = MODE_TERMINE;
      }
      continue;
    }

    wb_motor_set_velocity(roue_g, borne(vg, -vmax, vmax));
    wb_motor_set_velocity(roue_d, borne(vd, -vmax, vmax));
  }

  wb_robot_cleanup();
  return 0;
}