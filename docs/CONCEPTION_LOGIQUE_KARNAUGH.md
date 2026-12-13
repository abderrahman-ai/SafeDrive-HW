# Conception Logique, Synthèse de Karnaugh et Étude Séquentielle

Ce document détaille la synthèse mathématique du superviseur matériel **`SafeDrive-HW`**, réalisée à partir des outils fondamentaux d'électronique numérique : algèbre de Boole, tables de vérité, tableaux de Karnaugh (code Gray), bascules D et bascule RS.

---

## 1. Bloc 1 — Voteur Majoritaire TMR (2-sur-3) et Diagnostic Capteurs

### 1.1 Cahier des charges
Trois capteurs numériques redondants d'obstacle $(S_1, S_2, S_3) \in \{0, 1\}^3$ surveillent la zone frontale de l'actionneur (`1` = obstacle détecté).
* **`OBS_VALID` (noté $O$)** : vaut `1` si **au moins 2 capteurs sur 3** détectent un obstacle (tolérance à la panne d'un capteur isolé — *Triple Modular Redundancy*).
* **`SENSOR_FAULT` (noté $E_{\mathrm{cap}}$)** : vaut `1` dès qu'un capteur contredit les deux autres (absence d'unanimité).

### 1.2 Table de vérité complète

| $S_1$ | $S_2$ | $S_3$ | `OBS_VALID` ($O$) | `SENSOR_FAULT` ($E_{\mathrm{cap}}$) | Interprétation physique |
| :---: | :---: | :---: | :---: | :---: | :--- |
| 0 | 0 | 0 | **0** | **0** | Voie libre (unanimité) |
| 0 | 0 | 1 | **0** | **1** | Bruit / défaut isolé sur $S_3$ (masqué) |
| 0 | 1 | 0 | **0** | **1** | Bruit / défaut isolé sur $S_2$ (masqué) |
| 0 | 1 | 1 | **1** | **1** | Obstacle validé ($S_1$ collé à `0` détecté) |
| 1 | 0 | 0 | **0** | **1** | Bruit / défaut isolé sur $S_1$ (masqué) |
| 1 | 0 | 1 | **1** | **1** | Obstacle validé ($S_2$ collé à `0` détecté) |
| 1 | 1 | 0 | **1** | **1** | Obstacle validé ($S_3$ collé à `0` détecté) |
| 1 | 1 | 1 | **1** | **0** | Obstacle validé (unanimité) |

### 1.3 Tableau de Karnaugh de `OBS_VALID` ($O$)

| $S_1 \backslash S_2 S_3$ | `00` | `01` | `11` | `10` |
| :---: | :---: | :---: | :---: | :---: |
| **`0`** | 0 | 0 | **1** | 0 |
| **`1`** | 0 | **1** | **1** | **1** |

**Regroupements optimaux (3 paires adjacentes) :**
1. Paire verticale colonne `11` ($S_1$ varie) $\rightarrow S_2 \cdot S_3$
2. Paire horizontale ligne `1`, colonnes `01` et `11` ($S_2$ varie) $\rightarrow S_1 \cdot S_3$
3. Paire horizontale ligne `1`, colonnes `11` et `10` ($S_3$ varie) $\rightarrow S_1 \cdot S_2$

$$O = S_1 S_2 + S_2 S_3 + S_1 S_3$$

### 1.4 Équation de diagnostic `SENSOR_FAULT` ($E_{\mathrm{cap}}$)
`SENSOR_FAULT` vaut `0` uniquement pour `000` et `111`. Il suffit donc de détecter une différence entre $S_1$ et $S_2$, **ou** une différence entre $S_2$ et $S_3$ via deux portes `XOR` :

$$E_{\mathrm{cap}} = (S_1 \oplus S_2) + (S_2 \oplus S_3)$$

---

## 2. Bloc 2 — Watchdog Matériel (Compteur Synchrone 2 bits + Bascule RS)

### 2.1 Pourquoi un compteur seul ne suffit pas ?
Un compteur binaire 2 bits compte les impulsions de l'horloge matérielle `WDT_CLK` :
`00` $\rightarrow$ `01` $\rightarrow$ `10` $\rightarrow$ `11` $\rightarrow$ **`00`**.
* Tant que le microcontrôleur C est actif, il envoie périodiquement une impulsion `HEARTBEAT_MCU = 1` ($H_{\mathrm{MCU}}$) sur le `Reset` des bascules D, maintenant le compteur à `00`.
* Si le programme C fige dans une boucle infinie (`while(1)`), le compteur atteint `11` au 3e front montant ($T_{\mathrm{out}} = Q_1 \cdot Q_0 = 1$).
* **Problème critique :** au 4e front d'horloge, le compteur repasse à `00`. Si l'on coupait le moteur uniquement avec $Q_1 \cdot Q_0$, le moteur redémarrerait tout seul un cycle plus tard.
* **Solution séquentielle :** la sortie $T_{\mathrm{out}} = Q_1 \cdot Q_0$ attaque l'entrée **`S` (Set)** d'une **bascule RS de verrouillage**. Dès que `11` est atteint une seule fois, `WDT_FAULT` ($W$) reste mémorisé à `1` jusqu'à une action humaine sur `MANUAL_RESET` ($R_{\mathrm{man}} = 1$).

### 2.2 Synthèse du compteur synchrone 2 bits avec 2 bascules D
Pour une bascule D, l'équation caractéristique est $Q^+ = D$.

| État présent $Q_1 Q_0$ | État suivant $Q_1^+ Q_0^+$ | Entrée $D_1 = Q_1^+$ | Entrée $D_0 = Q_0^+$ | Sortie $T_{\mathrm{out}}$ |
| :---: | :---: | :---: | :---: | :---: |
| `0 0` | `0 1` | 0 | 1 | 0 |
| `0 1` | `1 0` | 1 | 0 | 0 |
| `1 0` | `1 1` | 1 | 1 | 0 |
| `1 1` | `0 0` | 0 | 0 | **1** |

**Équations d'excitation directes :**
* $D_0 = \overline{Q_0}$
* $D_1 = \overline{Q_1} Q_0 + Q_1 \overline{Q_0} = Q_1 \oplus Q_0$
* $T_{\mathrm{out}} = Q_1 \cdot Q_0$
* $R_{\mathrm{DFF}} = H_{\mathrm{MCU}} + R_{\mathrm{man}}$

### 2.3 Table de fonctionnement de la bascule RS de sécurité (`WDT_FAULT`)
* $S = T_{\mathrm{out}} = Q_1 \cdot Q_0$
* $R = R_{\mathrm{man}}$ (`MANUAL_RESET`, qui force simultanément $Q_1 Q_0 = 00$, donc $S = 0$, évitant l'état interdit $S = R = 1$)

| `TIMEOUT` ($S$) | `MANUAL_RESET` ($R$) | `WDT_FAULT` ($W^+$) | Comportement |
| :---: | :---: | :---: | :--- |
| 0 | 0 | $W$ (mémoire) | Maintien de l'état (sain ou verrouillé) |
| 1 | 0 | **1** | Verrouillage immédiat en sécurité (*Fail-Safe*) |
| 0 | 1 | **0** | Réarmement manuel par l'opérateur |

---

## 3. Bloc 3 — Verrouillage Pont en H Anti-Court-Circuit (Karnaugh à 4 variables)

### 3.1 Définition des 4 entrées et des spécifications de sécurité
Soient les 4 variables booléennes :
* $F$ (`CMD_FWD`) : demande logicielle Marche Avant issue du microcontrôleur C
* $R$ (`CMD_REV`) : demande logicielle Marche Arrière issue du microcontrôleur C
* $O$ (`OBS_VALID`) : obstacle frontal confirmé par le voteur 2-sur-3
* $W$ (`WDT_FAULT`) : défaut critique CPU verrouillé par la bascule RS du Watchdog

**Règles matérielles impératives :**
1. **Protection Anti-Shoot-Through :** si le code C envoie $(F=1, R=1)$, les deux branches du pont en H doivent être forcées à `(0, 0)` pour empêcher la destruction thermique des MOSFET.
2. **Coupure totale sur crash CPU :** si $W = 1$, aucun mouvement n'est autorisé (`MOSFET_FWD = 0` et `MOSFET_REV = 0`).
3. **Dégagement directionnel sur obstacle :** si un obstacle est devant ($O = 1$), la marche avant est bloquée (`MOSFET_FWD = 0`), mais la marche arrière reste autorisée (`MOSFET_REV = 1` si $F=0, R=1, W=0$) afin de permettre la manœuvre de recul.

### 3.2 Table de vérité à 16 lignes $(F, R, O, W)$

| $F$ | $R$ | $O$ | $W$ | `MOSFET_FWD` ($M_{\mathrm{FWD}}$) | `MOSFET_REV` ($M_{\mathrm{REV}}$) | `SHOOT_ERR` ($F \cdot R$) | Justification |
| :-: | :-: | :-: | :-: | :---: | :---: | :---: | :--- |
| 0 | 0 | 0 | 0 | 0 | 0 | 0 | Arrêt normal |
| 0 | 0 | 0 | 1 | 0 | 0 | 0 | Arrêt + Watchdog en faute |
| 0 | 0 | 1 | 0 | 0 | 0 | 0 | Arrêt devant obstacle |
| 0 | 0 | 1 | 1 | 0 | 0 | 0 | Arrêt + Obstacle + Watchdog |
| 0 | 1 | 0 | 0 | 0 | **1** | 0 | Marche arrière normale |
| 0 | 1 | 0 | 1 | 0 | 0 | 0 | Bloqué par Watchdog ($W=1$) |
| 0 | 1 | 1 | 0 | 0 | **1** | 0 | Manœuvre de recul autorisée malgré obstacle frontal |
| 0 | 1 | 1 | 1 | 0 | 0 | 0 | Bloqué par Watchdog ($W=1$) |
| 1 | 0 | 0 | 0 | **1** | 0 | 0 | Marche avant normale |
| 1 | 0 | 0 | 1 | 0 | 0 | 0 | Bloqué par Watchdog ($W=1$) |
| 1 | 0 | 1 | 0 | 0 | 0 | 0 | Collision évitée ($O=1$ coupe l'avant) |
| 1 | 0 | 1 | 1 | 0 | 0 | 0 | Bloqué par Obstacle + Watchdog |
| 1 | 1 | 0 | 0 | **0** | **0** | **1** | Court-circuit logiciel bloqué |
| 1 | 1 | 0 | 1 | **0** | **0** | **1** | Court-circuit logiciel bloqué |
| 1 | 1 | 1 | 0 | **0** | **0** | **1** | Court-circuit logiciel bloqué |
| 1 | 1 | 1 | 1 | **0** | **0** | **1** | Court-circuit logiciel bloqué |

### 3.3 Tableau de Karnaugh de `MOSFET_FWD` ($M_{\mathrm{FWD}}$)

| $FR \backslash OW$ | `00` | `01` | `11` | `10` |
| :---: | :---: | :---: | :---: | :---: |
| **`00`** | 0 | 0 | 0 | 0 |
| **`01`** | 0 | 0 | 0 | 0 |
| **`11`** | 0 | 0 | 0 | 0 |
| **`10`** | **1** | 0 | 0 | 0 |

Un unique minterme isolé en $(FR = 10, OW = 00)$ :

$$M_{\mathrm{FWD}} = F \cdot \overline{R} \cdot \overline{O} \cdot \overline{W}$$

### 3.4 Tableau de Karnaugh de `MOSFET_REV` ($M_{\mathrm{REV}}$)

| $FR \backslash OW$ | `00` | `01` | `11` | `10` |
| :---: | :---: | :---: | :---: | :---: |
| **`00`** | 0 | 0 | 0 | 0 |
| **`01`** | **1** | 0 | 0 | **1** |
| **`11`** | 0 | 0 | 0 | 0 |
| **`10`** | 0 | 0 | 0 | 0 |

**Regroupement par adjacence torique (colonnes extrêmes `00` et `10` sur la ligne `01`) :**
* Sur la ligne `01` : $F = 0$ et $R = 1$ ($\overline{F} \cdot R$).
* Entre les colonnes `00` ($O=0, W=0$) et `10` ($O=1, W=0$) : $O$ change d'état et s'élimine, tandis que $W = 0$ ($\overline{W}$) reste constant.

$$M_{\mathrm{REV}} = \overline{F} \cdot R \cdot \overline{W}$$

### 3.5 Équation d'alarme matérielle `SYS_ALARM` ($A_{\mathrm{sys}}$)
L'alarme matérielle signale toute anomalie (tentative de court-circuit logiciel, crash CPU Watchdog ou capteur discordant) :

$$A_{\mathrm{sys}} = (F \cdot R) + W + E_{\mathrm{cap}}$$

---

## 4. Preuve Algébrique d'Invariance de Sécurité (*Zero Shoot-Through*)

Pour qu'un court-circuit de bras de pont (*Shoot-Through*) survienne, il faudrait avoir simultanément $M_{\mathrm{FWD}} = 1$ et $M_{\mathrm{REV}} = 1$. Calculons leur produit booléen :

$$M_{\mathrm{FWD}} \cdot M_{\mathrm{REV}} = \left(F \cdot \overline{R} \cdot \overline{O} \cdot \overline{W}\right) \cdot \left(\overline{F} \cdot R \cdot \overline{W}\right)$$

Par commutativité et associativité du ET logique, puisque $F \cdot \overline{F} = 0$ et $R \cdot \overline{R} = 0$ :

$$M_{\mathrm{FWD}} \cdot M_{\mathrm{REV}} = \underbrace{(F \cdot \overline{F})}_{0} \cdot \underbrace{(R \cdot \overline{R})}_{0} \cdot \overline{O} \cdot \overline{W} \equiv 0 \quad \forall (F, R, O, W) \in \{0, 1\}^4$$

Le court-circuit est donc mathématiquement et physiquement impossible, indépendamment de tout bug ou corruption mémoire dans le programme C.
