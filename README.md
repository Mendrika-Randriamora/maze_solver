# Maze Solver — robot suiveur de ligne en simulation Webots

Simulation d'un petit robot différentiel capable de **résoudre un labyrinthe tracé au sol** (ligne noire sur fond blanc), puis de **rejouer le chemin optimal** trouvé.

Le projet contient le modèle 3D du robot, le monde Webots, la texture du labyrinthe et un contrôleur C qui implémente toute la logique : calibration des capteurs, suivi de ligne par PID, détection d'intersections, virages, exploration complète du labyrinthe avec construction d'un **graphe métrique**, calcul du **plus court chemin (Dijkstra)** et « speed run ».

Démonstration de la simulation (Cliquez pour voir la video en complet)

<p align="center">
  <a href="https://youtu.be/PdVB5kZm1Bw">
    <img src="https://github.com/Mendrika-Randriamora/maze_solver/blob/main/docs/robot-maze.png" alt="Voir la démo" width="600" />
  </a>
</p>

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
| 1 | `DRY_RUN` | Il **explore tout le labyrinthe** (toutes les sorties), construit un **graphe** de nœuds et de segments dont les longueurs sont mesurées à l'odométrie, et repère la case d'arrivée. |
| 2 | `SPEED_RUN` | Le **plus court chemin** entre le départ et l'arrivée est calculé par **Dijkstra**, puis **rejoué** à l'aveugle depuis le départ, virage par virage, avec un chrono. |

C'est donc un projet de **simulation de robot de type maze solver**, avec une vraie machine à états, de l'odométrie et une boucle d'asservissement — pas seulement un « suit la ligne ».

Le projet est fait pour être **porté sur un robot réel** : toute la géométrie (entraxe des roues, rayon des roues, position de la barre de capteurs, largeur de ligne) est paramétrée en mètres dans le contrôleur, et les vitesses sont exprimées en **rad/s de roue**, ce qui se transpose directement sur des moteurs CC.

---

## 2. Structure du dépôt

```text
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
│   ├── labyrinthe_4.png           # labyrinthe actuel (1024×1024), appliqué au sol
│   └── labyrinthe.png             # ancien labyrinthe (1536×1536, non utilisé par le .wbt)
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

- un `RectangleArena` de **2,4 m × 2,4 m** dont le sol est recouvert de `textures/labyrinthe_4.png` ;
- le robot (`Robot`), posé en bas à gauche du labyrinthe, à l'extrémité de la ligne de départ, tourné de 180° (`rotation 0 0 1 3.14159`) ;
- un `basicTimeStep` de **8 ms**.

Le grand **carré noir plein** du labyrinthe (en haut à gauche sur la texture) est la **zone d'arrivée** : quand les 8 capteurs voient du noir en même temps pendant au moins 5 cm, le robot considère qu'il est arrivé.

Le monde utilise des `EXTERNPROTO` pointant vers GitHub (Webots R2027a) : **un accès Internet est nécessaire au premier lancement** pour télécharger les PROTO standards (fond, lumière, arène).

> La texture actuelle fait 1024×1024 (puissance de 2) et le châssis a `castShadows FALSE` : les warnings de redimensionnement de texture et de maillage trop triangulaire n'apparaissent plus.

### Le robot

| Élément | Détail dans le `.wbt` |
| --- | --- |
| Châssis | maillage `body_court.obj` (`castShadows FALSE`), masse totale **0,15 kg** |
| Roues | 2 × `HingeJoint` (`wheel_l`, `wheel_r`), rayon **10,5 mm**, masse 10 g chacune |
| Moteurs | `RotationalMotor` en mode vitesse, `maxVelocity 30 rad/s` |
| Capteurs de position | `wheel_l_sensor`, `wheel_r_sensor` (odométrie) |
| Capteurs IR | `s0` … `s7`, `DistanceSensor` de type `infra-red`, espacés de **10 mm**, 4,5 mm au-dessus du sol |
| Patin avant | sphère de collision à l'avant, matériau `skid` avec **frottement nul** (le robot glisse sur l'avant) |
| Contrôleur | `maze_controller` |

Disposition des capteurs (vus de dessus, l'avant du robot est vers **−x**) :

```text
        avant du robot
   s0  s1  s2  s3  s4  s5  s6  s7
   └────── 70 mm ─────────────┘
```

Les capteurs `s0`/`s1` forment le **groupe gauche**, `s6`/`s7` le **groupe droit**, et `s3`/`s4` le **centre**. C'est cette répartition qui permet de distinguer « je suis sur la ligne », « je suis au milieu d'un carrefour » et « il y a une branche à gauche / à droite ».

### Un mot sur les capteurs IR simulés

Dans Webots, chaque capteur est un `DistanceSensor` avec une table de correspondance :

```wbt
lookupTable [ 0 1000 0, 0.015 0 0 ]
```

La valeur renvoyée dépend de la surface vue sous le capteur. Sur cette scène, la calibration donne typiquement :

```text
noir ≈ 0      (ligne noire)
blanc ≈ 446   (sol blanc)
```

C'est exactement le comportement d'un capteur à réflexion réel (plus la surface est claire, plus la lumière réfléchie est forte), ce qui rend le portage sur un **QTR-8** direct.

---

## 4. Comment fonctionne le contrôleur

Fichier : `controllers/maze_controller/maze_controller.c`.

### 4.1 Boucle principale

Vue simplifiée de la boucle :

```c
while (wb_robot_step(pas) != -1) {
    temps += dt;
    lire_capteurs();          // 8 valeurs
    normaliser();             // 1 = noir, 0 = blanc
    odo = RAYON_ROUE * (pg + pd) / 2.0;      // distance parcourue
    cap = RAYON_ROUE * (pd - pg) / ECART_ROUES;  // cap cumulé
    switch (etat) { AVANCER, DETECTER, TOURNER, DEMI_TOUR_BUT }
    appliquer_vitesses(vg, vd);
}
```

La période de contrôle vaut `basicTimeStep × MULT_PAS` = 8 ms × 2 = **16 ms** (62,5 Hz), ce qui laisse le temps de faire le PID et les calculs d'odométrie.

Au démarrage, `graphe_init()` crée le **nœud 0** (la position de départ) avec une seule sortie, vers l'avant. Toute la suite du parcours s'appuie sur ce graphe (voir [4.7](#47-graphe-métrique-et-exploration)).

Les deux roues sont pilotées en **mode vitesse** (`wb_motor_set_position(..., INFINITY)`), et toutes les commandes sont saturées à `vmax` avant d'être envoyées.

### 4.2 Calibration

Pendant les **0,3 à 0,5 s** qui suivent le démarrage, le robot reste immobile et mesure :

- `noir` = moyenne de `s3` et `s4` (les deux capteurs centraux, posés sur la ligne) ;
- `blanc` = moyenne de `s0` et `s7` (les capteurs extérieurs, sur le sol blanc).

Si l'écart `|blanc − noir|` est inférieur à 20, le contrôleur reste arrêté (aucun mouvement) : les capteurs ne distinguent pas la ligne du sol.

Cette calibration permet ensuite de **normaliser chaque capteur** entre 0 et 1 :

```c
w[i] = borne((blanc - v[i]) / (blanc - noir), 0.0, 1.0);
```

→ `w[i] = 1` sur du noir, `0` sur du blanc. Tous les seuils du code sont exprimés dans cette unité, donc indépendants de la luminosité et du modèle de capteur.

### 4.3 Position de la ligne (erreur du PID)

```c
position(w, &visible) : moyenne pondérée des capteurs
```

- On utilise d'abord les **4 capteurs du milieu** (`s2`…`s5`), avec les poids `i − 3.5` : la position vaut 0 quand la ligne est parfaitement centrée, négative à gauche, positive à droite, et sature à ±3,5.
- Si ces 4 capteurs ne voient pas assez de noir (somme < `SEUIL_LIGNE = 0.3`), on refait le calcul sur les **8 capteurs** : c'est le cas quand la ligne est très décalée (virage serré, sortie de carrefour).
- Si personne ne voit la ligne, `visible = 0`.

Cette astuce « 4 puis 8 capteurs » évite qu'un capteur extérieur qui accroche une branche latérale ne fausse la position.

### 4.4 Odométrie

Les deux `PositionSensor` donnent l'angle des roues en radians. Le contrôleur en déduit :

```c
odo = RAYON_ROUE * (pg + pd) / 2.0;             // mètres parcourus
cap = RAYON_ROUE * (pd - pg) / ECART_ROUES;     // rotation cumulée (rad)
```

`odo` sert à mesurer les distances (avancer de 6 cm, attendre 3,6 cm avant de décider, détecter une impasse après 2 cm sans ligne…). `cap` sert à savoir si le robot a assez tourné avant de s'arrêter sur la nouvelle ligne.

### 4.5 Asservissement PID

```c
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

```mermaid
stateDiagram-v2
    [*] --> AVANCER
    AVANCER --> DETECTER : s0+s1 noirs ou s6+s7 noirs (intersection)
    AVANCER --> TOURNER : ligne perdue depuis 2 cm (impasse → 'U')
    DETECTER --> AVANCER : décision 'F'
    DETECTER --> TOURNER : décision 'L' / 'R' / 'U'
    TOURNER --> AVANCER : ancienne ligne quittée + nouvelle ligne centrée + angle mini
    AVANCER --> DEMI_TOUR_BUT : arrivée + exploration non terminée
    DETECTER --> DEMI_TOUR_BUT : arrivée + exploration non terminée
    DEMI_TOUR_BUT --> AVANCER : demi-tour effectué, sortie du carré noir
```

#### `AVANCER` — suivi de ligne

- Détection de carrefour : **`s0` et `s1` noirs** (branche à gauche) **ou `s6` et `s7` noirs** (branche à droite), à condition d'être sorti du « verrou » (`odo >= verrou`). Le verrou empêche de re-détecter le même carrefour juste après l'avoir traité.
- Si `sortie_but` est actif (le robot vient de quitter le carré noir d'arrivée), toute détection est suspendue et le PID suit la ligne jusqu'à sortir du carré (`actifs <= 4` et aucun groupe extérieur noir).
- Si plus aucune ligne n'est visible, on continue tout droit à mi-vitesse pendant `D_IMPASSE = 2 cm`. Au-delà :
  - en **dry run**, si la dernière décision était `'F'` et qu'on est à moins de 10 cm de l'intersection (`apres_F`), ce n'était pas une impasse : la branche « tout droit » n'existait pas. `pas_de_ligne_devant()` efface cette sortie du nœud, choisit une nouvelle direction et le robot tourne depuis l'intersection ;
  - sinon, le dry run appelle `explorer(odo, 0, 0, 0)` (impasse : le nœud n'a que la sortie arrière), puis le robot fait un demi-tour `'U'` (`TOURNER`).
- Sinon, on applique le PID.

#### `DETECTER` — lecture du carrefour

Le robot vient de voir une branche latérale. Il **continue tout droit à `V_BASE`** (sans PID : le PID suivrait la branche latérale) pendant `D_CHECK = 3,6 cm`, puis relève l'état des capteurs :

- `f_gauche` : `s0`+`s1` noirs ;
- `devant` : `s3` ou `s4` noirs ;
- `f_droite` : `s6`+`s7` noirs.

Ce délai est nécessaire car, au moment où les capteurs extérieurs accrochent la branche, la barre n'est pas encore au centre du carrefour : il faut avancer un peu pour savoir s'il y a aussi une branche en face. La décision attend aussi que `actifs < NB` (si les 8 capteurs sont noirs, on est sur le carré d'arrivée : on attend).

Ensuite :

- **en dry run** : `explorer(det_odo0, f_gauche, devant, f_droite)` met à jour le graphe et choisit la direction (voir [4.7](#47-graphe-métrique-et-exploration)) ;
- **en speed run** : la décision est le caractère suivant du plan calculé par Dijkstra (`plan[i_plan++]`) ; si elle est incompatible avec les branches réellement vues, un message `ATTENTION : plan 'X' impossible` est affiché ;
- si la décision est `'F'`, on repart en `AVANCER` avec un nouveau verrou ; sinon on continue jusqu'à `d_avance` puis on passe en `TOURNER`.

#### `TOURNER` — virage en deux temps

Contrairement à ce que son nom suggère (`R_ARC`), le virage n'est pas un arc continu. Il se fait en **deux phases** :

1. **Propulsion** : avancer tout droit à `V_PROP = 10 rad/s` sur `D_PROP = 6 cm`, pour que la barre de capteurs dépasse le carrefour et ne reste pas collée à l'ancienne ligne.
2. **Rotation sur place** : roues en sens opposés à `V_ROT = 6 rad/s` (`-6/+6` pour gauche/demi-tour, `+6/-6` pour droite).

La rotation s'arrête quand **les deux conditions** sont réunies :

- le robot a d'abord **quitté l'ancienne ligne** (`s3` et `s4` ne voient plus de noir) ;
- la **nouvelle ligne est centrée** (`s3` et `s4` voient du noir) **et** l'angle parcouru depuis le début de la rotation dépasse `ANGLE_MIN_ARC = 83°` (ou `ANGLE_MIN_U = 177°` pour un demi-tour).

Le seuil d'angle est une sécurité : sans lui, le robot pourrait s'arrêter sur une ligne voisine du carrefour (par exemple la branche d'à côté) au lieu de finir son virage. Un garde-fou `T_MAX_VIRAGE = 15 s` abandonne le virage et rend la main à `AVANCER` si quelque chose se passe mal.

**Recalage de cap** : à l'arrêt du virage, le contrôleur convertit l'angle réellement parcouru en quarts de tour (`quarts = lround(angle / (π/2))`) et le compare à l'attendu (1 quart pour `L`/`R`, 2 pour `U`). En dry run, si le robot a dû tourner plus que prévu (la branche demandée n'existait pas), `dir_courante` est recalée sur la réalité et la sortie fantôme est retirée du nœud (`ATTENTION : virage 'L' de 2 quarts, cap recale.`).

Après un demi-tour, le verrou est relâché immédiatement (`verrou = odo`) car la barre peut se retrouver sur le carrefour voisin et il faut pouvoir le voir.

#### Détection d'arrivée

Le carré noir d'arrivée est détecté quand **les 8 capteurs voient du noir en continu pendant `D_ARRIVEE = 5 cm`** :

- `noir_odo0` mémorise l'odométrie au moment où `actifs == 8` (et est remis à `-1` dès qu'un capteur cesse de voir du noir) ;
- l'arrivée est validée quand `odo - noir_odo0 >= 0.05 m` dans les états `AVANCER` ou `DETECTER`.

Ce seuil évite les fausses arrivées : une simple ligne transversale ne fait que 2,8 cm de large, alors que le carré d'arrivée mesure environ 30 cm.

#### `DEMI_TOUR_BUT` — arrivée pendant l'exploration

Quand l'arrivée est atteinte en dry run, `atteindre_but(noir_odo0)` enregistre le nœud d'arrivée dans le graphe (`but = courant`) et fait pivoter le cap de 180° (on repartira en arrière).

- S'il reste des sorties à explorer (`prochaine_direction() >= 0`) : le robot entre en `DEMI_TOUR_BUT`. Il avance de `D_BUT = 17 cm` dans le carré noir, tourne sur place jusqu'à `angle >= 3.0 rad` avec `s3`/`s4` sur une ligne (ou `3.5 rad`), puis repart en `AVANCER` avec `sortie_but = 1` pour quitter le carré sans déclencher de fausse détection.
- S'il n'y a plus rien à explorer : `fin_explo` déclenche le calcul du plan, l'affichage du bilan et la pause de 10 s avant le speed run.

En speed run, l'arrivée met simplement le robot en `MODE_TERMINE` et affiche le chrono.

### 4.7 Graphe métrique et exploration

Toute la logique d'exploration repose sur un **graphe métrique** construit en ligne pendant le dry run.

**Repère de directions.** Le code utilise quatre directions absolues : `NORD = 0` (+y), `EST = 1` (+x), `SUD = 2` (−y), `OUEST = 3` (−x). C'est un **repère local** dont l'axe `NORD` est la direction de départ du robot (dans le monde, le robot démarre tourné vers +x par `rotation 0 0 1 3.14159`). Seuls les écarts entre directions comptent pour les décisions, via :

```c
static char delta(int de, int vers) { return "FRUL"[(vers - de + 4) % 4]; }
```

`F` = même direction, `R` = +1 quart (rotation horaire), `U` = +2 quarts, `L` = +3 quarts.

**Structure d'un nœud** (`Noeud`, jusqu'à `MAX_NOEUDS = 256`) :

| Champ | Rôle |
| --- | --- |
| `x`, `y` | position du nœud en mètres, relative au départ (intégrée à l'odométrie) |
| `sorties` | masque de 4 bits : une ligne part dans la direction `d` |
| `voisin[4]` | nœud voisin dans la direction `d` (`-1` = sortie pas encore explorée) |
| `lg[4]` | longueur mesurée du segment vers ce voisin |
| `rate[4]` | nombre de fois où la sortie n'a pas été revue (détection de sorties fantômes) |

**`arriver(odo)`** — appelée à chaque nœud atteint :

1. la longueur du segment est `L = odo − odo_ref` (la dernière position de référence est mise à jour) ;
2. si le voisin est inconnu, sa position estimée est `(x + DX[d]·L, y + DY[d]·L)` ;
3. si un nœud **existant** est à moins de `TOL_NOEUD = 10 cm` et n'a pas encore d'arête de retour, on le réutilise (fermeture de boucle) ; sinon on crée un nouveau nœud ;
4. l'arête est ajoutée dans les deux sens avec sa longueur, et `courant` devient le nœud atteint.

**`explorer(odo, g, f, dr)`** — décision à une intersection pendant le dry run :

1. **Fausse détection** : si l'arête courante est déjà connue et qu'on a parcouru moins que `lg − 12 cm`, la détection est ignorée (`Detection ignoree : ...`) et le robot continue tout droit (`'F'`). Cela évite de créer un nœud parasite quand le robot croise une autre ligne au milieu d'un segment.
2. `arriver(odo)` met à jour le graphe ; les sorties vues sont ajoutées : gauche (`dir + 3`), devant (`dir`), droite (`dir + 1`). La direction arrière est toujours considérée comme vue (c'est d'où l'on vient).
3. `prochaine_direction()` propose une direction absolue. Si elle n'est **pas** dans les sorties vues et pas encore explorée à ce nœud, c'est une **sortie fantôme** : elle est masquée pour cette décision (`cachees`) et `rate[d]` est incrémenté. Au deuxième échec de confirmation, elle est oubliée définitivement (`Sortie fantome oubliee au noeud N`).
4. La décision relative (`delta`) est renvoyée et `dir_courante` est mise à jour.

**`prochaine_direction()`** — quelle sortie explorer ensuite :

- lance **deux Dijkstra** : les distances depuis le départ (`0`) et depuis le nœud courant ;
- parcourt tous les nœuds et toutes les sorties non explorées, dans l'ordre de préférence locale **gauche → tout droit → droite → demi-tour** (`ordre = {3, 0, 1, 2}`) ;
- avec `EXPLORATION_COMPLETE = 1` (valeur par défaut), **toutes** les sorties sont visitées : la carte du labyrinthe est complète avant le speed run ;
- avec `EXPLORATION_COMPLETE = 0`, une sortie est écartée si le meilleur chemin possible en passant par elle (`d0[i] + |dx| + |dy|`, borne inférieure de Manhattan vers l'arrivée) ne peut pas battre le meilleur chemin connu de plus de `MARGE_GAIN = 0.15 m` ;
- choisit la sortie non explorée la **plus proche** en distance de graphe depuis le nœud courant, puis suit le plus court chemin du graphe pour s'y rendre (premier pas de la chaîne `pred`) ;
- renvoie `-1` quand il n'y a plus rien à explorer.

**`pas_de_ligne_devant()`** — correction quand une branche « tout droit » enregistrée n'existe pas : la sortie est retirée du nœud et une nouvelle direction est choisie.

**`atteindre_but(odo)`** — enregistre le nœud d'arrivée, fixe le cap à l'opposé (demi-tour) et renvoie `1` s'il reste des sorties à explorer.

Cette approche remplace l'ancienne simplification LSRB : le robot n'enregistre plus une simple suite de décisions mais une **carte** du labyrinthe, ce qui permet de trouver le plus court chemin même si l'exploration a visité des impasses ou des boucles.

### 4.8 Plus court chemin : Dijkstra et speed run

**`dijkstra(src, dist, pred)`** est un Dijkstra classique en O(N²) (sans file de priorité, largement suffisant pour `MAX_NOEUDS = 256`), dont les poids d'arêtes sont les **longueurs mesurées** `lg[d]`. Particularité : le nœud d'arrivée est terminal (`if (u == but && u != src) continue;`), on ne le traverse jamais pour rejoindre un autre nœud.

**`calculer_plan()`** :

1. lance Dijkstra depuis le nœud de départ `0` ;
2. reconstruit la chaîne de nœuds de l'arrivée vers le départ via `pred` ;
3. pour chaque nœud intermédiaire `i`, calcule le virage relatif :

```c
plan[n_plan++] = delta(dir_vers(chemin[i + 1], chemin[i]),
                       dir_vers(chemin[i], chemin[i - 1]));
```

   c'est-à-dire la direction de sortie par rapport à la direction d'arrivée ;
4. renvoie la longueur totale `dist[but]` et affiche :

```text
Exploration finie (<temps> s, <N> decisions). Plus court : <L> m, <M> decisions : <plan>
Remets le robot au depart (10.0 s).
```

**Le speed run** consomme ensuite `plan` décision par décision à chaque intersection (`i_plan++`). S'il n'y a plus de caractère, il continue tout droit (`'F'`). Si la décision prévue est impossible au vu des branches réellement détectées (`'L'` sans branche à gauche, etc.), un avertissement est affiché mais le robot tente quand même le virage ; le recalage de cap de `TOURNER` le remet dans le bon axe.

> **Remise au départ nécessaire.** Le contrôleur l'affiche lui-même : `Remets le robot au depart (10.0 s)`. Il ne déplace pas le robot. Sur un robot réel, on le repose à la main sur la ligne de départ pendant la pause de 10 s. Dans la simulation actuelle, il n'y a pas de `Supervisor` pour le téléporter : le robot reste sur la case d'arrivée et le speed run se termine aussitôt. Voir [Limites](#7-limites-et-pistes-damélioration).

### 4.8 Paramètres principaux

Tous les réglages sont regroupés en haut du fichier :

| Constante | Valeur | Rôle |
| --- | --- | --- |
| `V_BASE` | 10 rad/s | vitesse de croisière (≈ **0,105 m/s**) |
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
| `D_BUT` | 0,17 m | avance dans le carré d'arrivée avant le demi-tour d'exploration |
| `D_ARRIVEE` | 0,05 m | durée (en distance) du « tout noir » pour valider l'arrivée |
| `MAX_NOEUDS` | 256 | taille maximale du graphe |
| `TOL_NOEUD` | 0,10 m | distance en dessous de laquelle deux nœuds sont fusionnés |
| `MARGE_GAIN` | 0,15 m | gain minimal pour explorer une sortie quand `EXPLORATION_COMPLETE = 0` |
| `EXPLORATION_COMPLETE` | 1 | 1 = visiter toutes les sorties avant le speed run |
| `T_PAUSE_LSRB` | 10 s | pause entre l'exploration et le speed run (le nom de la constante a été conservé) |
| `MULT_PAS` | 2 | période de contrôle = 2 pas de simulation (16 ms) |

### 4.9 Exemple de sortie console

```text
Calibration : noir=0 blanc=446
[EXPLO t=   3.2s] noeud  1 (0.00,0.24) -> L
[EXPLO t=   7.5s] noeud  2 (-0.26,0.24) -> F
[EXPLO t=  10.0s] noeud  3 (-0.52,0.24) -> L
...
ARRIVEE trouvee a t=...
Un chemin plus court est possible : exploration.
...
[EXPLO t= ...] impasse -> U
...
Exploration finie (<t> s, <N> decisions). Plus court : <L> m, <M> decisions : <plan>
Remets le robot au depart (10.0 s).
Demarrage SPEED RUN a t=...
[SPEED RUN t=...s] dec -> L
...
ARRIVEE SPEED RUN a t=... (temps de course : ... s, exploration : ... s).
```

Le speed run suppose que le robot soit replacé au départ : dans la simulation, il reste sur la case d'arrivée et le speed run se termine dès qu'il la détecte à nouveau. Sur le robot réel, on le repose sur la ligne de départ pendant la pause de 10 s.

---

## 5. Lancer la simulation

### Prérequis

- **Webots R2027a** (le monde est en `#VRML_SIM R2027a`) ;
- un compilateur C (`gcc`/`clang`) et `make` pour reconstruire le contrôleur ;
- Internet au premier lancement (téléchargement des `EXTERNPROTO`).

### Étapes

1. Ouvrir Webots, puis `File > Open World…` et choisir **`worlds/robot-maze.wbt`**.
2. Le contrôleur se compile automatiquement au premier lancement. Pour le reconstruire à la main :

   ```bash
   cd controllers/maze_controller
   make            # nécessite la variable WEBOTS_HOME
   ```

   ou utiliser le bouton **Build** de l'éditeur de contrôleur.

3. Cliquer sur **Play**. La console affiche la calibration, les nœuds explorés (`[EXPLO ...]`), le bilan de l'exploration et le plan du plus court chemin, puis le speed run.
4. Pour accélérer : `Run > Fast` (ou `--mode=fast` en ligne de commande).

Exemple en ligne de commande, sans interface :

```bash
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/robot-maze.wbt
```

### Réglages utiles

- **Changer le labyrinthe** : remplacer l'image utilisée par `ImageTexture` dans `robot-maze.wbt` (actuellement `textures/labyrinthe_4.png`). Garder une image carrée ; la zone noire pleine sert d'arrivée.
- **Changer la position de départ** : `translation` et `rotation` du nœud `Robot` dans `robot-maze.wbt` (le robot doit être sur la ligne de départ, barre perpendiculaire à la ligne).
- **Robot trop lent / trop rapide** : `V_BASE`, puis `KP`/`KD`.
- **Le robot coupe les virages** : augmenter `D_PROP` ou `ANGLE_MIN_ARC`.
- **Il s'arrête sur la mauvaise ligne** : augmenter `ANGLE_MIN_ARC` / `ANGLE_MIN_U`.
- **Le graphe a des nœuds en double** : augmenter légèrement `TOL_NOEUD` (ou vérifier l'odométrie).
- **Exploration trop longue** : mettre `EXPLORATION_COMPLETE` à `0` pour n'explorer que les sorties qui peuvent battre le chemin courant (`MARGE_GAIN`).

---

## 6. Construire le robot en vrai

Le contrôleur a été écrit pour être transposable : les distances sont en mètres, les vitesses en rad/s de roue, et les capteurs sont normalisés. Voici comment passer du `.wbt` à un robot physique.

### 6.1 Vue d'ensemble du matériel

| Fonction | Composant conseillé | Remarques |
| --- | --- | --- |
| Capteurs de ligne | **QTR-8A** (8 voies, sortie analogique) ou **QTR-8RC** (8 voies, sortie RC à chronométrer) | 8 capteurs, pas de 9,5 mm — très proche des 10 mm simulés |
| Cerveau | **ESP32** (recommandé) ou **Arduino Mega** | l'ESP32 a 8 canaux ADC utilisables ; l'Uno n'a que 6 entrées analogiques |
| Moteurs | **2 × N20 CC 6 V avec encodeur** (réducteur ~100:1 à 150:1) | encodeur hall → odométrie comme `wheel_*_sensor` |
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
| PWM | LEDC, 16 canaux, 20 kHz | 15 canaux, ~490 Hz par défaut |
| Encodeurs | PCNT matériel (compteurs dédiés) | interruptions externes (2, 3, 18, 19, 20, 21) |
| Fréquence | 240 MHz | 16 MHz |
| Intérêt | largement suffisant pour 62,5 Hz de contrôle + 2 boucles de vitesse | plus simple, mais plus lent et plus gros |

**Recommandation** : ESP32. Il permet de faire tourner la boucle principale à 62,5 Hz, les deux asservissements de vitesse d'encodeurs à 100 Hz et de garder du temps pour la télémétrie.

### 6.4 Moteurs N20 et driver

- Choisir des **N20 6 V avec encodeur** (quadrature, 2 canaux). La vitesse de croisière simulée est de 0,105 m/s (10 rad/s) : avec des roues de 21 mm (Ø), il faut environ 95 tr/min en sortie d'arbre, soit un réducteur d'environ **100:1 à 150:1**.
- **Driver** : DRV8833 (2,7–10,8 V, 1,2 A continu) ou TB6612FNG. Relier `VM` à la batterie, `VCC` en logique 3,3 V, et **GND commun** avec l'ESP32 et le QTR.
- **Encodeurs** : `CPR = PPR × 4 × rapport de réduction` impulsions par tour de roue (ex. 7 PPR × 4 × 30 = 840). C'est l'équivalent des `PositionSensor` du simulateur.
- **Important** : en simulation, `wb_motor_set_velocity()` impose directement la vitesse angulaire. Un moteur CC réel, lui, réagit à une **tension**. Il faut donc une boucle **PI de vitesse par roue** (encodeur → vitesse mesurée → PWM) pour que `vg` et `vd` du PID aient le même sens qu'en simulation. Sans cela, le robot sera beaucoup moins précis dans les virages.

Correspondance des vitesses simulées → réelles (roue r = 10,5 mm) :

| Commande | rad/s | Vitesse linéaire |
| --- | --- | --- |
| `V_BASE` | 10 | 0,105 m/s |
| `V_PROP` | 10 | 0,105 m/s |
| `V_ROT` | 6 | 0,063 m/s (roue) |

Si vous utilisez des roues de **32 mm** (r = 16 mm), gardez la même vitesse linéaire : `V_BASE = 0,105 / 0,016 ≈ 6,6 rad/s`, et mettez à jour `RAYON_ROUE`.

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

```cpp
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

```cpp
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

```cpp
// Appelée à 100 Hz : encodeur -> rad/s -> PI -> PWM
float asservirRoue(float cible, float mesure, float dt, float *integ) {
  float err = cible - mesure;
  *integ = constrain(*integ + err * dt, -50, 50);
  float pwm = 120.0f * err + 40.0f * (*integ);   // à régler
  return constrain(pwm, -255, 255);
}
```

**d) Conserver la machine à états et le PID**

Le code de `AVANCER` / `DETECTER` / `TOURNER` / `DEMI_TOUR_BUT`, la fonction `position()`, le graphe (`arriver`, `explorer`, `prochaine_direction`), Dijkstra et les seuils se recopient presque tels quels : ils ne dépendent que de `w[]`, `odo` et `cap`. Remplacer `wb_robot_step()` par un `loop()` cadencé à 16 ms (timer ou `millis()`), et `wb_motor_set_velocity()` par la consigne des boucles de vitesse.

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

Commencer à **basse vitesse** (`V_BASE = 5 rad/s`) avant de remonter.
La constante `TOL_NOEUD` (10 cm) est aussi à adapter à la taille réelle de votre labyrinthe.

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

- [ ] QTR-8 monté à 3–6 mm du sol, pas de 9,5 mm, ligne centrée entre `s3` et `s4`.
- [ ] Tension des sorties QTR compatible avec l'ADC (3,3 V ou pont diviseur).
- [ ] Masse commune entre driver, ESP32 et capteurs.
- [ ] Roues tournent dans le bon sens (`wheel_l` positif = avancer).
- [ ] Encodeurs comptent dans le bon sens et `CPR` vérifié à la main.
- [ ] Calibration : écart blanc/noir suffisant (équivalent du seuil 20 du code).
- [ ] `V_BASE` réglé pour ~0,1 m/s maximum (10 rad/s avec des roues de Ø 21 mm).
- [ ] Premier essai sur une piste simple (ligne droite + un virage) avant le labyrinthe complet.
- [ ] Vérifier le dry run dans la console, puis le speed run.

---

## 7. Limites et pistes d'amélioration

- **Le speed run ne se replace pas au départ** : le contrôleur l'affiche (`Remets le robot au depart (10.0 s).`) mais ne déplace pas le robot — il n'y a pas de `Supervisor` dans le monde. Dans la simulation, le robot reste sur la case d'arrivée et le speed run s'achève aussitôt. Piste : ajouter `supervisor TRUE` au nœud `Robot`, puis dans la phase `MODE_PAUSE_5S` appeler `wb_supervisor_field_set_sf_vec3f` sur la `translation` du robot (et remettre l'odométrie à zéro).
- **Exploration complète coûteuse** : avec `EXPLORATION_COMPLETE 1`, le robot visite toutes les sorties (y compris impasses et boucles) avant le speed run. Mettre la constante à `0` pour une exploration guidée par `MARGE_GAIN`, au prix d'une carte moins complète.
- **Graphe dépendant de l'odométrie** : les positions des nœuds sont intégrées à partir des roues ; l'erreur s'accumule, surtout sur un long parcours réel. Les mécanismes `TOL_NOEUD` (fusion à 10 cm) et `rate` (sorties fantômes) absorbent les petits écarts, mais pas une dérive importante.
- **Détection d'arrivée** : il faut 5 cm consécutifs avec les 8 capteurs noirs. Une zone d'arrivée plus petite que la barre ne serait pas détectée ; une ligne transversale (2,8 cm) ne déclenche pas de fausse arrivée.
- **Odométrie sans correction** : le cap est intégré à partir des roues ; pas de recalage extérieur.
- **Réglage du PID fixe** : un gain adaptatif (selon la vitesse ou l'erreur) améliorerait la tenue à haute vitesse.
- **Noms historiques** : `T_PAUSE_LSRB`, `MODE_PAUSE_5S` et le commentaire d'en-tête (`controllers/maze_solver/maze_solver.c`) datent de l'ancienne version LSRB / pause 5 s, alors que la constante vaut 10 s et que la LSRB a été remplacée par Dijkstra.

---

## 8. Crédits

- Simulation : **Webots R2027a** (Cyberbotics).
- Modélisation 3D du robot : **Blender** et **FreeCAD** (maillages `obj/`).
- Labyrinthe : texture `textures/labyrinthe_4.png`, ligne noire sur fond blanc.
- Contrôleur : C, API Webots, machine à états + PID + graphe métrique + exploration + Dijkstra.

La démo (`docs/export.gif`, `docs/export.mp4`) a été rendue directement depuis Webots.
