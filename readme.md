#  Projet Tumbller — SAÉ 3.2

**Équipe :** CARRA · NAZON
**Carte :** Arduino Nano (ATmega328P)
**Version :** `v2.2.0` — Jalon 2 validé

> Les versions finales de chaque jalon sont disponibles dans **[Releases](../../releases)**.
> Les étapes intermédiaires sont consultables dans l'historique des commits des branches `jalon1`, `jalon2` et `jalon3`.

---

##  Sommaire

- [Fonctionnement](#️-fonctionnement-de-la-version-v220)
- [Compilation](#-compilation)
- [Paramètres de réglage](#️-paramètres-de-réglage)
- [Historique des versions](#-historique-des-versions)

---

##  Fonctionnement de la version v2.2.0

###  Scénario d'utilisation

| Étape | Action | État |
|:---:|---|:---:|
| 1 | **Mise sous tension** : les moteurs sont coupés, le robot reste immobile. | `STATE_STOP` |
| 2 | **1er appui sur D10** : si le robot est couché, il donne une impulsion pour se relever. | `STATE_RISING` |
| 3 | **Robot droit (±22°)** : l'équilibre se verrouille automatiquement. | `STATE_BALANCE` |
| 4 | **Échec du relevage** : sans redressement en 1,5 s, retour à l'arrêt. | `STATE_STOP` |
| 5 | **2e appui sur D10** : coupure immédiate des moteurs. | `STATE_STOP` |
| 6 | **Sécurité chute** : au-delà de ±22° en équilibre, les moteurs se coupent automatiquement. | `STATE_STOP` |

###  Estimation de l'angle : filtre complémentaire

Depuis la v2.2.0, le **filtre de Kalman est remplacé par un filtre complémentaire**. Toutes les 5 ms, il combine les deux capteurs du MPU6050 :

| Capteur | Point fort | Point faible | Poids |
|---|---|---|:---:|
| **Gyroscope** | Rapide et précis à court terme | Dérive avec le temps | ~99 % |
| **Accéléromètre** | Juste à long terme | Bruité par les vibrations | ~1 % |

> **Formule :** `angle = α × (angle + gyro × dt) + (1 − α) × angle_accéléromètre`
> avec `α = τ / (τ + dt)` ≈ 0,99 pour τ = 0,5 s et dt = 5 ms.

**Améliorations apportées :**
- **Initialisation immédiate :** au premier cycle, l'angle part de la valeur de l'accéléromètre au lieu de 0. Il est donc juste dès le premier appui, même robot couché.
- **Correction du biais gyro :** une estimation lente compense la dérive du gyroscope, comme le faisait le Kalman.
- **Code plus léger :** environ 3 fois moins de calculs, et chaque ligne est justifiable.
---

##  Compilation

| Élément | Valeur |
|---|---|
| Carte | Arduino Nano (ATmega328P) |
| Dépendances | Aucune bibliothèque tierce. Uniquement `<Arduino.h>` et `<Wire.h>` |
| Moniteur série | 115200 bauds |
| Fichier | Un seul `.ino` autonome |

---

##  Historique des versions

Chaque étape de l'épuration a été testée sur le robot puis publiée en Release, afin de pouvoir revenir en arrière en cas de régression.
<details>
<summary><kbd>
### 🔹 v1.0.0 — Code constructeur d'origine
</kbd><i>(Dérouler)</i></summary>

- **Ce qui a été fait :** mise en ligne du programme d'usine Elegoo tel quel, sans modification.
- **Pourquoi :** conserver une base de référence fonctionnelle avant de commencer le nettoyage.

</details>

<details>
<summary><kbd>
### 🔹 v1.1.0 — Passage en un seul fichier `.ino` autonome
</kbd></summary>
  
- **Ce qui a été fait :**
  - Suppression de tous les fichiers `.h` et `.cpp` annexes : modules d'origine et bibliothèques tierces.
  - Regroupement de tout le code d'équilibrage dans un seul `.ino` : lecture directe du MPU6050 en I2C, filtre de Kalman intégré, cadencement à 5 ms et lecture des encodeurs via les registres de l'Arduino.
  - Conservation des gains PID d'origine.
- **Pourquoi :** le projet d'origine contenait une vingtaine de fichiers, avec beaucoup de fonctions inutiles pour le Jalon 1 (Bluetooth, infrarouge, ultrasons, animations LED) et des bibliothèques qui posaient des problèmes de compilation. Un fichier unique rend le code plus léger, lisible et compilable sur n'importe quel PC.
- **Validation :** ✅ compilation sans erreur et équilibre conservé.
</details>

<details>
  <summary><kbd>
### 🔹 v1.2.0 — Bouton poussoir et machine à états
  </kbd></summary>
  
- **Ce qui a été fait :**
  - Gestion du bouton poussoir D10 avec anti-rebond de 500 ms.
  - Machine à 2 états : `STATE_STOP` et `STATE_BALANCE`.
  - 1er appui : démarrage de l'équilibre si le robot est tenu droit (±22°). 2e appui : coupure des moteurs.
- **Pourquoi :** le code d'origine démarrait seul après un délai fixe, ce qui manquait de sécurité pour les tests. Le relevage autonome est reporté au Jalon 2.
- **Validation :** ✅ démarrage sécurisé au bouton, refus si robot incliné, arrêt d'urgence.

</details>

<details>
  <summary><kbd>
### 🔹 v1.3.0 — Réglage PID et validation du Jalon 1
  </kbd></summary>
  
- **Ce qui a été fait :**
  - Ajustement des gains PID : `KP_BALANCE = 48.0`, `KD_BALANCE = 0.85`, `KP_SPEED = 7.5`, `KI_SPEED = 0.15`.
  - Finalisation et mise au propre des commentaires du `.ino`.
- **Pourquoi :** avec les gains d'origine, le robot était trop nerveux et accélérait fortement au moindre contact. Ces réglages donnent un équilibre statique plus calme et stable.
- **Validation :**
  - ✅ Équilibre statique ≥ 60 s (EX1)
  - ✅ Résistance aux chocs légers
  - ✅ Coupure de sécurité en cas de chute

</details>
---

### 🔹 v2.1.0 — Relevage autonome au bouton

- **Ce qui a été fait :**
  - Ajout d'un 3e état `STATE_RISING` dans la machine à états.
  - 1er appui sur D10 : si le robot est couché (au-delà de ±30°), une impulsion moteur de 120 ms le redresse, puis l'équilibre se verrouille dès qu'il entre dans ±22°.
  - Abandon automatique si le robot n'est pas relevé en 1,5 s.
  - Conservation des gains PID de la v1.3.0.
- **Pourquoi :** permettre au robot de démarrer seul depuis la position couchée, objectif du Jalon 2.
- **Validation :**
  - ✅ Relevage depuis la position couchée vers l'avant
  - ✅ Relevage depuis la position couchée vers l'arrière
  - ✅ Passage automatique en équilibre une fois droit
  - ✅ Retour à l'arrêt en cas d'échec du relevage (timeout 1,5 s)
  - ✅ Arrêt d'urgence au 2e appui et coupure de sécurité en cas de chute conservés


### 🔹 v2.2.0 - Remplacement du filtre de Kalman
---

<p align="center"><i>SAÉ 3.2 — Projet Tumbller</i></p>
