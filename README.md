# Maze Solver — robot suiveur de ligne en simulation Webots

Simulation d'un petit robot différentiel capable de **résoudre un labyrinthe tracé au sol** (ligne noire sur fond blanc), puis de **rejouer le chemin optimal** trouvé.

Le projet contient le modèle 3D du robot, le monde Webots, la texture du labyrinthe et un contrôleur C qui implémente toute la logique : calibration des capteurs, suivi de ligne par PID, détection d'intersections, virages, exploration, simplification du chemin (règle **LSRB**) et « speed run ».

Démonstration de la simulation

> La vidéo complète est disponible dans [`docs/export.mp4`](docs/export.mp4) (1920×1080, \~3 min). Le rendu fixe du robot est dans [`docs/robot-maze.png`](docs/robot-maze.png). Le GIF pèse \~13 Mo : si votre navigateur ou GitHub ne l'affiche pas, utilisez le MP4.

---

## Sommaire

1. [Le projet](#1-le-projet)
2. [Structure du dépôt](#2-structure-du-dépôt)
3. [Le monde de simulation](#3-le-monde-de-simulation)
4. [Comment fonctionne le contrôleur](#4-comment-fonctionne-le-contrôleur)
5. [Lancer la simulation](#5-lancer-la-simulation)
6. [Construire le robot en vrai](#6-construire-le-robot-en-vrai)
7. [Limites et pistes d'amélioration](#7-limites-et-pistes-damélioration)
8. [Crédits](#8-crédits)

---

## 1. Le projet

Le robot est un **châssis à deux roues motrices** avec un patin à l'avant, équipé d'une **barre de 8 capteurs infrarouges** à réflexion. Il se déplace sur une piste blanche sur laquelle sont tracées des lignes noires formant un labyrinthe.

Objectif, en deux manches :

| Manche | Nom dans le code | Ce que fait le robot |
| --- | --- | --- |
| 1 | `DRY_RUN` | Il **explore** le labyrinthe avec une stratégie simple (priorité à gauche), s'arrête à l'arrivée et **enregistre chaque décision** (`L`, `F`, `R`, `U`). |
| 2 | `SPEED_RUN` | Le chemin enregistré est **simplifié** (règle LSRB), puis **rejoué** à l'aveugle depuis le départ, virage par virage, avec un chrono. |

C'est donc un projet de **simulation de robot de type maze solver**, avec une vraie machine à états, de l'odométrie et une boucle d'asservissement — pas seulement un « suit la ligne ».

Le projet est fait pour être **porté sur un robot réel** : toute la géométrie (entraxe des roues, rayon des roues, position de la barre de capteurs, largeur de ligne) est paramétrée en mètres dans le contrôleur, et les vitesses sont exprimées en **rad/s de roue**, ce qui se transpose directement sur des moteurs CC.

---

## 2. Structure du dépôt

```
maze/
├── controllers/
│   └── maze_controller/
│       ├── maze_controller.c      # tout le cerveau du robot (C, API Webots)
│       ├── Makefile               # Makefile standard Webots
│       └── maze_controller        # binaire compilé (généré)
├── worlds/
│   ├── maze.wbt                   # arène vide (point de départ du projet)
│   └── robot-maze.wbt             # scène complète : arène + texture + robot
├── textures/
│   └── labyrinthe.png             # le labyrinthe (1536×1536), appliqué au sol
├── obj/
│   ├── body_court.obj             # châssis (maillage, unités : mm)
│   ├── wheel_l.obj                # roue gauche
│   └── wheel_r.obj                # roue droite
├── docs/
│   ├── export.gif                 # démo animée (utilisée ci-dessus)
│   ├── export.mp4                 # démo vidéo
│   └── robot-maze.png             # rendu du robot
├── plugins/  libraries/  protos/  # dossiers standards Webots (vides ici)
```

Les maillages `obj/` sont modélisés en **millimètres** et insérés avec `Transform { scale 0.001 0.001 0.001 }`. Ils peuvent servir de base pour une impression 3D du châssis réel.

---

## 3. Le monde de simulation

### La scène

`worlds/robot-maze.wbt` contient :

- un `RectangleArena` de **2,4 m × 2,4 m** dont le sol est recouvert de `textures/labyrinthe.png` ;
- le robot (`Robot`), posé en bas à droite du labyrinthe, sur l'extrémité d'une ligne ;
- un `basicTimeStep` de **8 ms**.

Le grand **carré noir plein** du labyrinthe (en bas à gauche sur la texture) est la **zone d'arrivée** : quand les 8 capteurs voient du noir en même temps, le robot considère qu'il est arrivé.

Le monde utilise des `EXTERNPROTO` pointant vers GitHub (Webots R2027a) : **un accès Internet est nécessaire au premier lancement** pour télécharger les PROTO standards (fond, lumière, arène).

> Deux warnings au chargement sont normaux et sans conséquence : la texture n'est pas une puissance de 2 (elle est redimensionnée) et le maillage du châssis a trop de triangles pour projeter des ombres.

### Le robot

| Élément | Détail dans le `.wbt` |
| --- | --- |
| Châssis | maillage `body_court.obj`, masse totale **0,15 kg** |
| Roues | 2 × `HingeJoint` (`wheel_l`, `wheel_r`), rayon **10,5 mm**, masse 10 g chacune |
| Moteurs | `RotationalMotor` en mode vitesse, `maxVelocity 30 rad/s` |
| Capteurs de position | `wheel_l_sensor`, `wheel_r_sensor` (odométrie) |
| Capteurs IR | `s0` … `s7`, `DistanceSensor` de type `infra-red`, espacés de **10 mm**, 4,5 mm au-dessus du sol |
| Patin avant | sphère de collision à l'avant, matériau `skid` avec **frottement nul** (le robot glisse sur l'avant) |
| Contrôleur | `maze_controller` |

Disposition des capteurs (vus de dessus, l'avant du robot est vers **−x**) :

```
        avant du robot
   s0  s1  s2  s3  s4  s5  s6  s7
   └────── 70 mm ─────────────┘
```

Les capteurs `s0`/`s1` forment le **groupe gauche**, `s6`/`s7` le **groupe droit**, et `s3`/`s4` le **centre**. C'est cette répartition qui permet de distinguer « je suis sur la ligne », « je suis au milieu d'un carrefour » et « il y a une branche à gauche / à droite ».

### Un mot sur les capteurs IR simulés

Dans Webots, chaque capteur est un `DistanceSensor` avec une table de correspondance :

```
lookupTable [ 0 1000 0, 0.015 0 0 ]
```

La valeur renvoyée dépend de la surface vue sous le capteur. Sur cette scène, la calibration donne typiquement :

```
noir ≈ 0      (ligne noire)
blanc ≈ 446   (sol blanc)
```

C'est exactement le comportement d'un capteur à réflexion réel (plus la surface est claire, plus la lumière réfléchie est forte), ce qui rend le portage sur un **QTR-8** direct.

---

## 4. Comment fonctionne le contrôleur

Fichier : `controllers/maze_controller/maze_controller.c`.

### 4.1 Boucle principale

Vue simplifiée de la boucle :

```
while (wb_robot_step(pas) != -1) {
    temps += dt;
    lire_capteurs();          // 8 valeurs
    normaliser();             // 1 = noir, 0 = blanc
    odo = RAYON_ROUE * (pg + pd) / 2.0;      // distance parcourue
    cap = RAYON_ROUE * (pd - pg) / ECART_ROUES;  // cap cumulé
    switch (etat) { AVANCER, DETECTER, TOURNER, FIN }
    appliquer_vitesses(vg, vd);
}
```

La période de contrôle vaut `basicTimeStep × MULT_PAS` = 8 ms × 2 = **16 ms** (62,5 Hz), ce qui laisse le temps de faire le PID et les calculs d'odométrie.

Les deux roues sont pilotées en **mode vitesse** (`wb_motor_set_position(..., INFINITY)`), et toutes les commandes sont saturées à `vmax` avant d'être envoyées.

### 4.2 Calibration

Pendant les **0,3 à 0,5 s** qui suivent le démarrage, le robot reste immobile et mesure :

- `noir` = moyenne de `s3` et `s4` (les deux capteurs centraux, posés sur la ligne) ;
- `blanc` = moyenne de `s0` et `s7` (les capteurs extérieurs, sur le sol blanc).

Si l'écart `|blanc − noir|` est inférieur à 20, le contrôleur affiche un avertissement et **ne bouge pas** : les capteurs ne distinguent pas la ligne du sol.

Cette calibration permet ensuite de **normaliser chaque capteur** entre 0 et 1 :

```
w[i] = borne((blanc - v[i]) / (blanc - noir), 0.0, 1.0);
```

→ `w[i] = 1` sur du noir, `0` sur du blanc. Tous les seuils du code sont exprimés dans cette unité, donc indépendants de la luminosité et du modèle de capteur.

### 4.3 Position de la ligne (erreur du PID)

```
position(w, &visible) : moyenne pondérée des capteurs
```

- On utilise d'abord les **4 capteurs du milieu** (`s2`…`s5`), avec les poids `i − 3.5` : la position vaut 0 quand la ligne est parfaitement centrée, négative à gauche, positive à droite, et sature à ±3,5.
- Si ces 4 capteurs ne voient pas assez de noir (somme \< `SEUIL_LIGNE = 0.3`), on refait le calcul sur les **8 capteurs** : c'est le cas quand la ligne est très décalée (virage serré, sortie de carrefour).
- Si personne ne voit la ligne, `visible = 0`.

Cette astuce « 4 puis 8 capteurs » évite qu'un capteur extérieur qui accroche une branche latérale ne fausse la position.

### 4.4 Odométrie

Les deux `PositionSensor` donnent l'angle des roues en radians. Le contrôleur en déduit :

```
odo = RAYON_ROUE * (pg + pd) / 2.0;             // mètres parcourus
cap = RAYON_ROUE * (pd - pg) / ECART_ROUES;     // rotation cumulée (rad)
```

`odo` sert à mesurer les distances (avancer de 6 cm, attendre 3,6 cm avant de décider, détecter une impasse après 2 cm sans ligne…). `cap` sert à savoir si le robot a assez tourné avant de s'arrêter sur la nouvelle ligne.

### 4.5 Asservissement PID

```
integ  = borne(integ + pos * dt, -I_MAX, I_MAX);
deriv  = 0.8 * deriv + 0.2 * ((pos - prec) / dt);   // dérivée filtrée
corr   = KP * pos + KI * integ + KD * deriv;

v_ligne = V_BASE * (1.0 - 0.4 * fabs(borne(pos, -3.5, 3.5)) / 3.5);
vg = v_ligne + corr;      // roue gauche
vd = v_ligne - corr;      // roue droite
```

Trois idées importantes :

1. **Correction différentielle** : si la ligne est à droite (`pos > 0`), la roue gauche accélère et la droite ralentit → le robot pivote vers la droite.
2. **Ralentissement en virage** : `v_ligne` diminue jusqu'à 60 % de `V_BASE` quand l'erreur est maximale. Le robot ralentit donc naturellement dans les courbes, ce qui stabilise le suivi.
3. **Gains fixes** : `KP = 4`, `KI = 0.2`, `KD = 0.5`, intégrale bornée à ±15, dérivée filtrée par un passe-bas (0,8 / 0,2) pour ne pas amplifier le bruit des capteurs.

L'intégrale et la dérivée sont **remises à zéro** (`pid_reset()`) à chaque virage terminé et au début du speed run, pour éviter de traîner un terme accumulé.

### 4.6 Machine à états

```
stateDiagram-v2
    [*] --> AVANCER
    AVANCER --> DETECTER : s0+s1 noirs ou s6+s7 noirs (carrefour)
    AVANCER --> TOURNER : ligne perdue depuis 2 cm (impasse → 'U')
    DETECTER --> AVANCER : décision 'F'
    DETECTER --> TOURNER : décision 'L' / 'R' / 'U'
    TOURNER --> AVANCER : ancienne ligne quittée + nouvelle ligne centrée + angle mini
    DETECTER --> FIN : les 8 capteurs voient du noir
    FIN --> [*]
```

#### `AVANCER` — suivi de ligne

- Détection de carrefour : **`s0`** **et** **`s1`** **noirs** (branche à gauche) **ou** **`s6`** **et** **`s7`** **noirs** (branche à droite), à condition d'être sorti du « verrou » (`odo >= verrou`). Le verrou empêche de re-détecter le même carrefour juste après l'avoir traité.
- Si plus aucune ligne n'est visible, on continue tout droit à mi-vitesse pendant `D_IMPASSE = 2 cm`. Au-delà, c'est une **impasse** : on enregistre `'U'` et on passe en `TOURNER` pour faire demi-tour.
- Sinon, on applique le PID.

#### `DETECTER` — lecture du carrefour

Le robot vient de voir une branche latérale. Il **continue tout droit** (en gardant le cap avec le PID tant que `s3`/`s4` voient la ligne) pendant `D_CHECK = 3,6 cm`, puis relève l'état des capteurs :

- `f_gauche` : `s0`+`s1` noirs ;
- `devant` : `s3` ou `s4` noirs ;
- `f_droite` : `s6`+`s7` noirs.

Ce délai est nécessaire car, au moment où les capteurs extérieurs accrochent la branche, la barre n'est pas encore au centre du carrefour : il faut avancer un peu pour savoir s'il y a aussi une branche en face.

Ensuite :

- **en dry run** : priorité **gauche → tout droit → droite → tout droit**, et la décision est enregistrée ;
- **en speed run** : la décision est lue dans le chemin LSRB pré-calculé (avec un repli « priorité à gauche » si le chemin est épuisé) ;
- si la décision est `'F'`, on repart en `AVANCER` avec un nouveau verrou ; sinon on continue jusqu'à `d_avance` puis on passe en `TOURNER`.

#### `TOURNER` — virage en deux temps

Contrairement à ce que son nom suggère (`R_ARC`), le virage n'est pas un arc continu. Il se fait en **deux phases** :

1. **Propulsion** : avancer tout droit à `V_PROP = 10 rad/s` sur `D_PROP = 6 cm`, pour que la barre de capteurs dépasse le carrefour et ne reste pas collée à l'ancienne ligne.
2. **Rotation sur place** : roues en sens opposés à `V_ROT = 6 rad/s` (`-6/+6` pour gauche/demi-tour, `+6/-6` pour droite).

La rotation s'arrête quand **les deux conditions** sont réunies :

- le robot a d'abord **quitté l'ancienne ligne** (`s3` et `s4` ne voient plus de noir) ;
- la **nouvelle ligne est centrée** (`s3` et `s4` voient du noir) **et** l'angle parcouru depuis le début de la rotation dépasse `ANGLE_MIN_ARC = 83°` (ou `ANGLE_MIN_U = 177°` pour un demi-tour).

Le seuil d'angle est une sécurité : sans lui, le robot pourrait s'arrêter sur une ligne voisine du carrefour (par exemple la branche d'à côté) au lieu de finir son virage. Un garde-fou `T_MAX_VIRAGE = 15 s` abandonne le virage et rend la main à `AVANCER` si quelque chose se passe mal.

Après un demi-tour, le verrou est relâché immédiatement (`verrou = odo`) car la barre peut se retrouver sur le carrefour voisin et il faut pouvoir le voir.

#### `FIN` — arrivée

Quand les **8 capteurs voient du noir** en même temps, le robot est sur le carré noir d'arrivée. Il avance encore de `D_PROP = 6 cm` pour se poser franchement dessus, puis s'arrête.

- En dry run : affichage du **temps de course** et de la **liste des décisions**, puis passage en `PAUSE_5S`.
- En speed run : affichage du **temps du speed run** et comparaison avec le dry run, puis `MODE_TERMINE`.

### 4.7 Du dry run au speed run : la règle LSRB

À l'arrivée du dry run, le contrôleur calcule le chemin optimal avec la simplification **LSRB** (*Left, Straight, Right, Back*), bien connue en robotique de labyrinthe.

Le principe : une séquence de trois décisions dont la deuxième est un demi-tour (`U`) peut être remplacée par une seule décision. On répète les règles jusqu'à ce qu'aucune ne s'applique plus :

| Motif | Remplacé par |
| --- | --- |
| `L U R` | `U` |
| `L U L` | `F` |
| `F U L` | `R` |
| `R U L` | `U` |
| `L U F` | `R` |
| `F U F` | `U` |
| `F U R` | `L` |
| `R U R` | `F` |
| `R U F` | `L` |

Exemple : `L U L` (à gauche, demi-tour, à gauche) se simplifie en `F` (tout droit) — l'aller-retour dans l'impasse disparaît. Le chemin final ne contient plus que les virages réellement utiles.

Exemple réel (34 décisions enregistrées, réduites à 18) :

```
34 decisions : LUFLLURFLLUFLLRLLUFLLFRLLULUFLLRLL
LSRB calcule (18 decisions) : RRLRLLRLRLLFRFLRLL
```

Après calcul, le robot affiche le chemin, attend **5 secondes** (`T_PAUSE_LSRB`), puis rejoue le chemin depuis le **point de départ**. Pendant le speed run, le robot **ne décide plus** : à chaque carrefour, il consomme le caractère suivant du chemin. S'il y a plus d'intersections que prévu (chemin incomplet), un repli « priorité à gauche » évite de rester bloqué.

> **Remise au départ nécessaire.** Le contrôleur ne replace pas le robot au départ : sur un robot réel, on le repose à la main sur la ligne de départ pendant la pause de 5 s. Dans la simulation actuelle, il n'y a pas de `Supervisor` pour le téléporter, donc le robot reste sur la case d'arrivée et le speed run se termine aussitôt (≈ 0,7 s). Voir [Limites](#7-limites-et-pistes-damélioration).

### 4.8 Paramètres principaux

Tous les réglages sont regroupés en haut du fichier :

| Constante | Valeur | Rôle |
| --- | --- | --- |
| `V_BASE` | 30 rad/s | vitesse de croisière (≈ **0,315 m/s**) |
| `KP` / `KI` / `KD` | 4 / 0,2 / 0,5 | gains du PID |
| `I_MAX` | 15 | borne de l'intégrale |
| `SEUIL_LIGNE` | 0,3 | seuil « la ligne est visible » |
| `SEUIL_NOIR` | 0,5 | seuil « ce capteur est sur du noir » |
| `RAYON_ROUE` | 0,0105 m | rayon des roues |
| `ECART_ROUES` | 0,146 m | entraxe des roues |
| `DIST_BARRE_ESSIEU` | 0,1025 m | axe des roues → barre de capteurs |
| `LARGEUR_LIGNE` | 0,028 m | largeur de la ligne |
| `D_CHECK` | 0,036 m | avance avant de lire le carrefour |
| `R_ARC` | 0,08 m | rayon nominal utilisé pour calculer `d_avance` |
| `V_PROP` / `D_PROP` | 10 rad/s / 0,06 m | propulsion avant rotation |
| `V_ROT` | 6 rad/s | vitesse de rotation sur place |
| `D_IMPASSE` | 0,02 m | distance sans ligne avant de conclure à une impasse |
| `D_VERROU` | 0,02 m | distance de verrou après une décision |
| `ANGLE_MIN_ARC` / `ANGLE_MIN_U` | 83° / 177° | angle minimal avant d'accepter l'arrêt du virage |
| `T_MAX_VIRAGE` | 15 s | sécurité anti-blocage |
| `T_PAUSE_LSRB` | 5 s | pause entre dry run et speed run |
| `MULT_PAS` | 2 | période de contrôle = 2 pas de simulation (16 ms) |

### 4.9 Sortie console (extrait d'une exécution réelle)

```
Calibration : noir=0 blanc=446
[DRY RUN t=   1.4s] decision  1 : L
[DRY RUN t=   4.5s] decision  2 : U
[DRY RUN t=   9.9s] decision  3 : F
...
[DRY RUN t= 105.8s] decision 34 : L
ARRIVEE DRY RUN a t=109.4 s (temps de course : 108.91 s). 34 decisions :
L U F L L U R F L L U F L L R L L U F L L F R L L U L U F L L R L L
LSRB calcule (18 decisions) : RRLRLLRLRLLFRFLRLL
Pause de 5.0 s avant le speed run...
Demarrage SPEED RUN a t=114.4 s
ARRIVEE SPEED RUN a t=115.2 s (temps de course : 0.72 s, dry run : 108.91 s).
```

Le `0.72 s` du speed run s'explique par le fait que le robot n'a pas été replacé au départ : il est encore sur le carré noir d'arrivée. Sur le robot réel, on le repose sur la ligne de départ pendant la pause ; le speed run rejoue alors réellement les 18 décisions.

---

## 5. Lancer la simulation

### Prérequis

- **Webots R2027a** (le monde est en `#VRML_SIM R2027a`) ;
- un compilateur C (`gcc`/`clang`) et `make` pour reconstruire le contrôleur ;
- Internet au premier lancement (téléchargement des `EXTERNPROTO`).

### Étapes

1. Ouvrir Webots, puis `File > Open World…` et choisir **`worlds/robot-maze.wbt`**.
2. Le contrôleur se compile automatiquement au premier lancement. Pour le reconstruire à la main :\
   cd controllers/maze\_controller\
   make            # nécessite la variable WEBOTS\_HOME

   ou utiliser le bouton **Build** de l'éditeur de contrôleur.

3. Cliquer sur **Play**. La console affiche la calibration, les décisions du dry run, le chemin LSRB puis le speed run.
4. Pour accélérer : `Run > Fast` (ou `--mode=fast` en ligne de commande).

Exemple en ligne de commande, sans interface :

```
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/robot-maze.wbt
```

### Réglages utiles

- **Changer le labyrinthe** : remplacer `textures/labyrinthe.png` (garder une image carrée, la zone noire pleine sert d'arrivée).
- **Changer la position de départ** : `translation` du nœud `Robot` dans `robot-maze.wbt`.
- **Robot trop lent / trop rapide** : `V_BASE`, puis `KP`/`KD`.
- **Le robot coupe les virages** : augmenter `D_PROP` ou `ANGLE_MIN_ARC`.
- **Il s'arrête sur la mauvaise ligne** : augmenter `ANGLE_MIN_ARC` / `ANGLE_MIN_U`.

---

## 6. Construire le robot en vrai

Le contrôleur a été écrit pour être transposable : les distances sont en mètres, les vitesses en rad/s de roue, et les capteurs sont normalisés. Voici comment passer du `.wbt` à un robot physique.

### 6.1 Vue d'ensemble du matériel

| Fonction | Composant conseillé | Remarques |
| --- | --- | --- |
| Capteurs de ligne | **QTR-8A** (8 voies, sortie analogique) ou **QTR-8RC** (8 voies, sortie RC à chronométrer) | 8 capteurs, pas de 9,5 mm — très proche des 10 mm simulés |
| Cerveau | **ESP32** (recommandé) ou **Arduino Mega** | l'ESP32 a 8 canaux ADC utilisables ; l'Uno n'a que 6 entrées analogiques |
| Moteurs | **2 × N20 CC 6 V avec encodeur** (réducteur \~30:1 à 100:1) | encodeur hall → odométrie comme `wheel_*_sensor` |
| Driver | **DRV8833** ou **TB6612FNG** | 2 ponts en H, 1,2–1,5 A par canal |
| Roues | Ø 21 mm (r = 10,5 mm) idéalement, sinon 32 mm | si le rayon change, **modifier** **`RAYON_ROUE`** |
| Alimentation | pack 6 V NiMH, ou 2S LiPo 7,4 V + buck 5 V | LiPo : limiter le PWM pour ne pas dépasser 6 V aux moteurs |
| Châssis | impression 3D à partir de `obj/body_court.obj` | prévoir un patin avant lisse (Téflon) |
| Divers | bouton start, LED d'état, condensateur 100 µF |  |

> **À propos de la référence « QTR-81 »** : chez Pololu, les modules 8 voies sont le **QTR-8A** (analogique) et le **QTR-8RC** (sortie RC). Les deux conviennent ; le QTR-8A est le plus simple à câbler sur un ESP32, le QTR-8RC est insensible à la lumière ambiante (mesure modulée).

### 6.2 Les capteurs IR : QTR-8

Le simulateur utilise 8 capteurs espacés de 10 mm, à 4,5 mm du sol, sur une ligne de 28 mm. Le QTR-8A a un pas de **9,5 mm** : la géométrie est donc quasi identique.

**Montage**

- Barre placée à **102,5 mm devant l'axe des roues** (valeur `DIST_BARRE_ESSIEU`), pour que les virages se comportent comme en simulation.
- Hauteur au-dessus du sol : **3 à 6 mm**. Trop haut → signal faible ; trop bas → la barre racle.
- Écarter les capteurs de la lumière ambiante : entretoises opaques ou gaine thermorétractable noire entre les LED.
- Largeur de ligne réelle : **25 à 30 mm** d'adhésif noir **mat** (le brillant réfléchit et fausse la mesure).

**Brochage du QTR-8A** (dans l'ordre `s0` → `s7`, gauche → droite) :

| Signal | ESP32 (ADC1) | Arduino Mega |
| --- | --- | --- |
| `s0` | GPIO 36 | A0 |
| `s1` | GPIO 37 | A1 |
| `s2` | GPIO 38 | A2 |
| `s3` | GPIO 39 | A3 |
| `s4` | GPIO 32 | A4 |
| `s5` | GPIO 33 | A5 |
| `s6` | GPIO 34 | A6 |
| `s7` | GPIO 35 | A7 |
| VCC | 3,3 V (ou 5 V + pont diviseur) | 5 V |
| GND | GND | GND |

**Attention à la tension** : le QTR-8A sort une tension proche de son alimentation (jusqu'à 5 V). L'ADC de l'ESP32 accepte **3,3 V maximum**. Deux solutions :

1. alimenter le QTR-8A en **3,3 V** (fonctionne, portée un peu réduite) ;
2. l'alimenter en 5 V et mettre un **pont diviseur** (ex. 10 kΩ / 20 kΩ) sur chaque sortie.

Sur un **Arduino Uno**, il n'y a que 6 entrées analogiques : utiliser un **QTR-8RC** sur 8 broches numériques (lecture par chronométrage), un multiplexeur 74HC4051, ou un ADC externe (ADS1115).

### 6.3 Le microcontrôleur : ESP32 ou Arduino

|  | ESP32 | Arduino Mega 2560 |
| --- | --- | --- |
| Entrées analogiques | 8 canaux ADC1 (36, 37, 38, 39, 32, 33, 34, 35) | 16 (A0–A15) |
| PWM | LEDC, 16 canaux, 20 kHz | 15 canaux, \~490 Hz par défaut |
| Encodeurs | PCNT matériel (compteurs dédiés) | interruptions externes (2, 3, 18, 19, 20, 21) |
| Fréquence | 240 MHz | 16 MHz |
| Intérêt | largement suffisant pour 62,5 Hz de contrôle + 2 boucles de vitesse | plus simple, mais plus lent et plus gros |

**Recommandation** : ESP32. Il permet de faire tourner la boucle principale à 62,5 Hz, les deux asservissements de vitesse d'encodeurs à 100 Hz et de garder du temps pour la télémétrie.

### 6.4 Moteurs N20 et driver

- Choisir des **N20 6 V avec encodeur** (quadrature, 2 canaux). Un réducteur **30:1** donne environ 300 tr/min à vide, soit \~0,33 m/s avec des roues de 21 mm — proche des 0,315 m/s de la simulation.
- **Driver** : DRV8833 (2,7–10,8 V, 1,2 A continu) ou TB6612FNG. Relier `VM` à la batterie, `VCC` en logique 3,3 V, et **GND commun** avec l'ESP32 et le QTR.
- **Encodeurs** : `CPR = PPR × 4 × rapport de réduction` impulsions par tour de roue (ex. 7 PPR × 4 × 30 = 840). C'est l'équivalent des `PositionSensor` du simulateur.
- **Important** : en simulation, `wb_motor_set_velocity()` impose directement la vitesse angulaire. Un moteur CC réel, lui, réagit à une **tension**. Il faut donc une boucle **PI de vitesse par roue** (encodeur → vitesse mesurée → PWM) pour que `vg` et `vd` du PID aient le même sens qu'en simulation. Sans cela, le robot sera beaucoup moins précis dans les virages.

Correspondance des vitesses simulées → réelles (roue r = 10,5 mm) :

| Commande | rad/s | Vitesse linéaire |
| --- | --- | --- |
| `V_BASE` | 30 | 0,315 m/s |
| `V_PROP` | 10 | 0,105 m/s |
| `V_ROT` | 6 | 0,063 m/s (roue) |

Si vous utilisez des roues de **32 mm** (r = 16 mm), gardez la même vitesse linéaire : `V_BASE = 0,315 / 0,016 ≈ 19,7 rad/s`, et mettez à jour `RAYON_ROUE`.

### 6.5 Alimentation

- **6 V NiMH** (5 éléments) : simple, tension proche des moteurs, un buck 5 V pour l'ESP32.
- **2S LiPo 7,4 V** : plus de couple, mais il faut limiter le PWM moteur (sinon 7,4 V aux N20 6 V) et un buck 5 V pour la logique.
- Découpler : **100 µF** sur `VM` du driver, **10 µF + 100 nF** près de l'ESP32.
- **Masse commune obligatoire** entre batterie, driver, ESP32 et QTR.
- Un **bouton start** est pratique : le robot doit rester immobile pendant la calibration (comme les 0,3–0,5 s simulées).

### 6.6 Câblage ESP32 (exemple)

| Fonction | GPIO | Notes |
| --- | --- | --- |
| `s0`…`s7` | 36, 37, 38, 39, 32, 33, 34, 35 | ADC1 uniquement (l'ADC2 est incompatible avec le Wi-Fi) |
| Moteur gauche PWM / IN1 / IN2 | 25 / 26 / 27 | DRV8833 |
| Moteur droit PWM / IN1 / IN2 | 14 / 16 / 17 | DRV8833 |
| Encodeur gauche A / B | 18 / 19 | entrées avec interruption |
| Encodeur droit A / B | 21 / 22 | entrées avec interruption |
| Bouton start | 4 | `INPUT_PULLUP` |
| LED d'état | 2 | LED intégrée |

> Éviter les GPIO 0, 2, 12 et 15 (broches de strapping) pour les actionneurs, et ne pas utiliser 6–11 (flash). Ce tableau vaut pour un **ESP32 classique (WROOM-32)** ; sur un module WROVER avec PSRAM, éviter aussi 16 et 17.

### 6.7 Portage du logiciel

La logique est déjà séparée en fonctions réutilisables. Sur Arduino/ESP32, il suffit de remplacer l'API Webots par des lectures/écritures de broches, en gardant **la même structure**.

**a) Lire et normaliser les capteurs**

```
const uint8_t PIN_S[8] = {36, 37, 38, 39, 32, 33, 34, 35}; // s0 → s7
float blanc = 0, noir = 0;
float w[8];

void calibrer() {
  // robot immobile, barre centrée sur la ligne (comme dans la simulation)
  delay(300);
  float n = 0, b = 0;
  for (int k = 0; k < 20; k++) {
    n += 0.5f * (analogRead(PIN_S[3]) + analogRead(PIN_S[4]));
    b += 0.5f * (analogRead(PIN_S[0]) + analogRead(PIN_S[7]));
    delay(10);
  }
  noir = n / 20.0f;      // ~0 sur la ligne
  blanc = b / 20.0f;     // ~4000 sur le sol blanc (ADC 12 bits)
}

void lireCapteurs() {
  for (int i = 0; i < 8; i++) {
    float v = analogRead(PIN_S[i]);
    w[i] = constrain((blanc - v) / (blanc - noir), 0.0f, 1.0f);
  }
}
```

> Sur un vrai robot, une calibration **par capteur** (min/max relevés en balayant la piste) est encore meilleure que la calibration globale `blanc`/`noir` de la simulation, car les phototransistors ne sont pas identiques.

**b) Récupérer l'odométrie depuis les encodeurs**

```
const float R_WHEEL = 0.0105f;
const float TRACK   = 0.146f;
const float CPR     = 7 * 4 * 30;   // PPR × 4 × réduction
volatile long ticksL = 0, ticksR = 0;

// angle de roue en radians, comme les PositionSensor de Webots
float angleRoueL() { return 2.0f * PI * ticksL / CPR; }
float angleRoueR() { return 2.0f * PI * ticksR / CPR; }

void odometrie(float *odo, float *cap) {
  float pg = angleRoueL();
  float pd = angleRoueR();
  *odo = R_WHEEL * (pg + pd) / 2.0f;
  *cap = R_WHEEL * (pd - pg) / TRACK;
}
```

**c) Boucle de vitesse par roue (le point clé du passage au réel)**

```
// Appelée à 100 Hz : encodeur -> rad/s -> PI -> PWM
float asservirRoue(float cible, float mesure, float dt, float *integ) {
  float err = cible - mesure;
  *integ = constrain(*integ + err * dt, -50, 50);
  float pwm = 120.0f * err + 40.0f * (*integ);   // à régler
  return constrain(pwm, -255, 255);
}
```

**d) Conserver la machine à états et le PID**

Le code de `AVANCER` / `DETECTER` / `TOURNER` / `FIN`, la fonction `position()`, le calcul LSRB et les seuils se recopient presque tels quels : ils ne dépendent que de `w[]`, `odo` et `cap`. Remplacer `wb_robot_step()` par un `loop()` cadencé à 16 ms (timer ou `millis()`), et `wb_motor_set_velocity()` par la consigne des boucles de vitesse.

**e) Adapter les constantes**

| Constante | À vérifier sur le robot réel |
| --- | --- |
| `RAYON_ROUE` | rayon mesuré de vos roues |
| `ECART_ROUES` | entraxe réel |
| `DIST_BARRE_ESSIEU` | position réelle de la barre |
| `LARGEUR_LIGNE` | largeur de votre adhésif |
| `V_BASE`, `V_PROP`, `V_ROT` | recalculées pour votre réducteur |
| `KP`, `KI`, `KD` | à réaccorder (voir ci-dessous) |

### 6.8 Réaccorder le PID sur le vrai robot

1. Mettre `KI = KD = 0`, augmenter `KP` jusqu'à ce que le robot suive la ligne en oscillant légèrement.
2. Réduire `KP` d'environ 30 %.
3. Ajouter `KD` pour amortir les oscillations (commencer à `0.1`, monter par pas de `0.1`).
4. Ajouter `KI` très petit (`0.05`–`0.2`) pour corriger un décalage constant.
5. Si le robot « décroche » dans les virages : baisser `V_BASE` ou augmenter le ralentissement (`0.4` dans `v_ligne`).

Commencer à **basse vitesse** (`V_BASE = 10 rad/s`) avant de remonter.

### 6.9 Différences simulation / réalité

| Point | Simulation | Réel |
| --- | --- | --- |
| Capteurs | bruit quasi nul, valeurs reproductibles | bruit, dérive thermique, lumière ambiante |
| Roues | aucun patinage, vitesse imposée | patinage, jeu mécanique, usure |
| Moteurs | vitesse = consigne | tension → couple → vitesse ; il faut une boucle PI |
| Châssis | masse 150 g, patin sans frottement | masse et frottements à mesurer |
| Batterie | infinie, tension constante | chute de tension → perte de vitesse |
| Sol | parfaitement plat | imperfections, poussière, reflets |
| Temps | accéléré | 100 % réel |

Conséquences pratiques : prévoir **une marge sur les seuils**, une **boucle de vitesse**, et **recalibrer à chaque changement de piste ou d'éclairage**.

### 6.10 Checklist de mise en route

- \[ \] QTR-8 monté à 3–6 mm du sol, pas de 9,5 mm, ligne centrée entre `s3` et `s4`.
- \[ \] Tension des sorties QTR compatible avec l'ADC (3,3 V ou pont diviseur).
- \[ \] Masse commune entre driver, ESP32 et capteurs.
- \[ \] Roues tournent dans le bon sens (`wheel_l` positif = avancer).
- \[ \] Encodeurs comptent dans le bon sens et `CPR` vérifié à la main.
- \[ \] Calibration : écart blanc/noir suffisant (équivalent du seuil 20 du code).
- \[ \] `V_BASE` réglé pour \~0,3 m/s maximum.
- \[ \] Premier essai sur une piste simple (ligne droite + un virage) avant le labyrinthe complet.
- \[ \] Vérifier le dry run dans la console, puis le speed run.

---

## 7. Limites et pistes d'amélioration

- **Le speed run ne se replace pas au départ** : le contrôleur n'a pas de `Supervisor` pour téléporter le robot pendant la pause de 5 s. Dans la simulation, il reste sur la case d'arrivée et le speed run s'achève aussitôt. Piste : ajouter `supervisor TRUE` au nœud `Robot`, puis dans la phase `PAUSE_5S` appeler `wb_supervisor_field_set_sf_vec3f` sur la `translation` du robot (et remettre l'odométrie à zéro).
- **Pas de vraie perception de l'arrivée** : le carré noir est détecté par « 8 capteurs noirs ». Une zone noire plus petite que la barre ne serait pas détectée.
- **Stratégie d'exploration simple** : priorité à gauche, sans carte du labyrinthe. Un vrai solveur (DFS avec pile, flood fill) serait plus robuste et produirait un chemin plus court dès le premier passage.
- **Chemin LSRB dépendant de l'exploration** : si le dry run prend un mauvais embranchement, le speed run le rejoue. Un repli de sécurité existe, mais pas de re-planification.
- **Odométrie sans correction** : le cap est intégré à partir des roues ; sur un long parcours réel, l'erreur s'accumule (la simulation est idéale).
- **Vitesses saturées** : `V_BASE = 30 rad/s` égale `maxVelocity`, donc la roue extérieure sature dans les virages serrés. Baisser `V_BASE` ou augmenter `maxVelocity` donne un suivi plus propre.
- **Réglage du PID fixe** : un gain adaptatif (selon la vitesse ou l'erreur) améliorerait la tenue à haute vitesse.

---

## 8. Crédits

- Simulation : **Webots R2027a** (Cyberbotics).
- Modélisation 3D du robot : **Blender** et **FreeCAD** (maillages `obj/`).
- Labyrinthe : texture `textures/labyrinthe.png`, ligne noire sur fond blanc.
- Contrôleur : C, API Webots, machine à états + PID + simplification LSRB.

La démo (`docs/export.gif`, `docs/export.mp4`) a été rendue directement depuis Webots.
