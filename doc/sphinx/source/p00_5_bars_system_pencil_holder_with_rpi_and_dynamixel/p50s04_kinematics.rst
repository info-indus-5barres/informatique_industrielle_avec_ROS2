.. _kinematics_models:

########################################
Modèles géométriques du système 5 barres
########################################

.. index:: modèle géométrique direct, modèle géométrique inverse, cinématique

Les modèles géométriques font le lien entre les angles des deux moteurs et la position du stylo.
Les notations (points, longueurs, angles, repère ``R0``) sont celles de la page :doc:`p50s02_mechanical_description`.

*************************************
Modèle géométrique direct
*************************************

Le modèle direct répond à la question : si les moteurs sont à ``q1`` et ``q4``, où est le stylo ?
On part des deux moteurs, on remonte chaque bras jusqu'à son coude, puis on cherche le point ``A3`` où les deux avant-bras se rejoignent.
Il reste ensuite à passer de ``A3`` au stylo.

.. figure:: resources/img/modele_direct.svg
   :align: center
   :width: 70%

   Construction du modèle direct, à l'échelle, dans la configuration de référence.

1. Les coudes A2 et A4
======================

Chaque bras tourne autour de son moteur, ``A1`` en ``(0, 0)`` et ``A5`` en ``(l0, 0)``.
Les coudes s'obtiennent en coordonnées polaires :

.. math::

   A_2 = \begin{pmatrix} l_1 \cos q_1 \\ l_1 \sin q_1 \end{pmatrix}
   \qquad
   A_4 = \begin{pmatrix} l_0 + l_4 \cos q_4 \\ l_4 \sin q_4 \end{pmatrix}

2. La chaîne peut-elle se fermer ?
==================================

``A3`` est à ``l2`` de ``A2`` et à ``l3`` de ``A4`` : c'est l'intersection de deux cercles.
Tout dépend de la distance entre leurs centres :

.. math::

   d = \| \overrightarrow{A_2 A_4} \|

Les deux cercles ne se coupent que si :

.. math::

   |l_2 - l_3| \le d \le l_2 + l_3

Si ``d`` est trop grand, les avant-bras sont trop courts pour se rejoindre.
Si ``d`` est trop petit, un cercle est entièrement dans l'autre.
Dans ces deux cas, il n'y a pas de solution et la fonction le signale (``std::nullopt`` en C++, ``None`` en Python).

3. Position de A3 par rapport à A2A4
====================================

On projette ``A3`` en ``H`` sur la droite ``(A2A4)``.
On note ``a = A2H`` et ``h = HA3``, ce qui coupe ``d`` en ``a`` et ``d - a``.

.. figure:: resources/img/intersection_cercles.svg
   :align: center
   :width: 70%

   Intersection des deux cercles, à l'échelle, dans la configuration de référence.

Les triangles ``A2HA3`` et ``A4HA3`` sont rectangles en ``H`` :

.. math::

   a^2 + h^2 = l_2^2
   \qquad
   (d - a)^2 + h^2 = l_3^2

En soustrayant les deux équations, ``h`` disparaît :

.. math::

   a = \frac{l_2^2 - l_3^2 + d^2}{2d}
   \qquad
   h = \sqrt{l_2^2 - a^2}

4. Choix du mode d'assemblage
=============================

Les deux cercles se coupent en deux points, un de chaque côté de ``(A2A4)`` : ``A3`` et ``A3'`` sur la figure du point 3.
Notre robot travaille avec ``A3`` à gauche du vecteur ``A2→A4``, c'est-à-dire le coude vers le haut, loin du bâti.
Avec ``u`` le vecteur unitaire de ``A2`` vers ``A4`` et ``n`` ce vecteur tourné de +90° :

.. math::

   \vec{u} = \frac{\overrightarrow{A_2 A_4}}{d} = \begin{pmatrix} u_x \\ u_y \end{pmatrix}
   \qquad
   \vec{n} = \begin{pmatrix} -u_y \\ u_x \end{pmatrix}
   \qquad
   A_3 = A_2 + a\,\vec{u} + h\,\vec{n}

*Remarque :* prendre ``-h`` donnerait l'autre mode d'assemblage.

5. Position du stylo
====================

Le stylo est fixé sur l'avant-bras gauche, décalé par rapport à ``A3``.
On construit le repère de cet avant-bras de la même façon qu'au point 4 :

.. math::

   \vec{u}_2 = \frac{\overrightarrow{A_2 A_3}}{l_2}
   \qquad
   \vec{v}_2 = \begin{pmatrix} -u_{2y} \\ u_{2x} \end{pmatrix}
   \qquad
   P = A_3 + \mathrm{pen\_dx}\,\vec{u}_2 + \mathrm{pen\_dy}\,\vec{v}_2

Exemple : la configuration de référence
=======================================

Pour vérifier le calcul à la main, voici les valeurs intermédiaires pour ``q1 = 90°`` et ``q4 = 65,92°`` :

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Grandeur
     - Valeur
   * - ``A2``
     - (0 ; 80) mm
   * - ``A4``
     - (170,21 ; 72,12) mm
   * - ``d``
     - 170,40 mm
   * - ``a`` et ``h``
     - 94,12 mm et 125,66 mm
   * - ``A3``
     - (99,83 ; 201,18) mm
   * - ``P``
     - (73,44 ; 202,18) mm

On retrouve la même position dans la simulation MuJoCo.
L'interface ``direct_gui`` démarre dans la configuration de référence et affiche la position du stylo mesurée dans la simulation :

.. figure:: resources/img/simulation_modele_direct.png
   :align: center
   :width: 90%

   Simulation MuJoCo dans la configuration de référence : le stylo est en (73,44 ; 202,18) mm, comme dans le calcul, et la boucle est bien fermée en ``A3``.

*Remarque :* la position du stylo mesurée sur la CAO est (73,45 ; 202,20) mm.
L'écart vient des arrondis de ``geometry.yaml`` : les tests, eux, prennent la géométrie dans le modèle de simulation.

Implémentation
==============

Le modèle direct est écrit en C++ et en Python, avec les mêmes étapes et les mêmes noms de variables :

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_kinematics/src/kinematics.cpp
   :language: cpp
   :start-at: std::optional<PenPosition> forwardKinematics
   :end-before: std::optional<JointAngles> inverseKinematics
   :caption: ``five_bars_kinematics/src/kinematics.cpp`` — modèle direct en C++

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_kinematics/five_bars_kinematics/kinematics.py
   :language: python
   :pyobject: forward_kinematics
   :caption: ``five_bars_kinematics/kinematics.py`` — modèle direct en Python

Vérification par les tests
==========================

Les tests comparent notre modèle à la simulation MuJoCo : on commande les moteurs simulés, on lit la position du stylo dans la simulation, et on la compare au résultat de notre fonction, à 0,1 mm près.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Test
     - Ce qu'il vérifie
   * - ``HomeConfiguration``
     - la position du stylo dans la configuration de référence
   * - ``MatchesMujocoSimulation``
     - 16 configurations, ``q1`` de 90° à 150° et ``q4`` de 20° à 80°
   * - ``PenOffsetIsTakenIntoAccount``
     - la distance entre ``A3`` et le stylo, pour détecter un oubli du décalage
   * - ``UnassemblableConfigurationReturnsNullopt``
     - une configuration possible a une solution, une configuration impossible n'en a pas

Les 4 tests passent, en C++ comme en Python :

.. figure:: resources/img/tests_modele_direct.png
   :align: center
   :width: 70%

   Tests du modèle direct dans le conteneur Docker : 4 tests en C++ (Google Test), puis 4 en Python (unittest).

*************************************
Modèle géométrique inverse
*************************************

Le modèle inverse répond à la question inverse : pour mettre le stylo en ``P = (x, y)``, à quels angles ``q1`` et ``q4`` faut-il placer les moteurs ?
C'est lui qu'utilise le nœud de dessin : on choisit les points à tracer, et le modèle inverse donne les consignes des moteurs.

L'idée est de remonter la chaîne à partir du stylo.
Le stylo est fixé sur l'avant-bras gauche : la chaîne ``A1 → A2 → P`` se comporte comme un bras à deux segments, ce qui donne ``A2`` et ``q1``.
On en déduit ``A3``, puis ``A4`` et ``q4`` par la chaîne droite ``A5 → A4 → A3``.

.. figure:: resources/img/modele_inverse.svg
   :align: center
   :width: 70%

   Construction du modèle inverse, à l'échelle, dans la configuration de référence.

Étape 1 : le stylo vu depuis A2
===============================

Dans le repère de l'avant-bras gauche (origine ``A2``, axe ``u2`` vers ``A3``), le stylo est à une position fixe : ``(l2 + pen_dx, pen_dy)``.
La distance ``A2P`` et l'angle entre ``A2A3`` et ``A2P`` sont donc des constantes du robot :

.. math::

   r = \| \overrightarrow{A_2 P} \| = \sqrt{(l_2 + \mathrm{pen\_dx})^2 + \mathrm{pen\_dy}^2}
   \qquad
   \varphi = \operatorname{atan2}(\mathrm{pen\_dy},\ l_2 + \mathrm{pen\_dx})

Pour notre robot, ``r`` vaut 142,56 mm et ``φ`` vaut 8,47° : le stylo est un peu à gauche de l'axe de l'avant-bras.

Étape 2 : trouver A2, puis q1
=============================

``A2`` est à ``l1`` de ``A1`` et à ``r`` de ``P`` : c'est encore une intersection de deux cercles, comme dans le modèle direct.
Avec ``D`` la distance de ``A1`` au stylo :

.. math::

   D = \| \overrightarrow{A_1 P} \| = \sqrt{x^2 + y^2}

Le point est atteignable par le bras gauche seulement si :

.. math::

   |l_1 - r| \le D \le l_1 + r

Sinon, il n'y a pas de solution.
C'est aussi le cas si ``D = 0`` : le stylo serait sur l'axe du moteur gauche.

On projette ``A2`` en ``H1`` sur la droite ``(A1P)`` et on applique Pythagore deux fois, exactement comme pour ``A3`` dans le modèle direct :

.. math::

   a = \frac{l_1^2 - r^2 + D^2}{2D}
   \qquad
   h = \sqrt{l_1^2 - a^2}

Notre robot travaille avec ``A2`` à gauche du vecteur ``A1→P``.
Avec ``w`` le vecteur unitaire de ``A1`` vers ``P`` et ``n1`` ce vecteur tourné de +90° :

.. math::

   \vec{w} = \frac{\overrightarrow{A_1 P}}{D} = \begin{pmatrix} w_x \\ w_y \end{pmatrix}
   \qquad
   \vec{n}_1 = \begin{pmatrix} -w_y \\ w_x \end{pmatrix}
   \qquad
   A_2 = A_1 + a\,\vec{w} + h\,\vec{n}_1

L'angle du moteur gauche est alors l'angle de ``A1A2`` :

.. math::

   q_1 = \operatorname{atan2}(y_{A_2},\ x_{A_2})

Étape 3 : trouver A3
====================

``A2P`` fait un angle ``φ`` avec l'avant-bras ``A2A3``.
On connaît la direction de ``A2P``, il suffit donc de retirer ``φ`` pour avoir celle de l'avant-bras :

.. math::

   \theta_2 = \operatorname{atan2}(y - y_{A_2},\ x - x_{A_2}) - \varphi
   \qquad
   A_3 = A_2 + l_2 \begin{pmatrix} \cos \theta_2 \\ \sin \theta_2 \end{pmatrix}

Étape 4 : trouver A4, puis q4
=============================

``A4`` est à ``l4`` de ``A5`` et à ``l3`` de ``A3`` : troisième intersection de deux cercles.
Avec ``E`` la distance de ``A5`` à ``A3`` :

.. math::

   E = \| \overrightarrow{A_5 A_3} \|
   \qquad
   |l_4 - l_3| \le E \le l_4 + l_3

Si cette condition n'est pas respectée, le bras droit ne peut pas rejoindre ``A3`` : pas de solution.
Sinon, avec ``H2`` la projection de ``A4`` sur ``(A5A3)`` :

.. math::

   b = \frac{l_4^2 - l_3^2 + E^2}{2E}
   \qquad
   k = \sqrt{l_4^2 - b^2}

Cette fois, ``A4`` doit être à **droite** du vecteur ``A5→A3``, d'où le signe moins :

.. math::

   \vec{e} = \frac{\overrightarrow{A_5 A_3}}{E} = \begin{pmatrix} e_x \\ e_y \end{pmatrix}
   \qquad
   \vec{n}_2 = \begin{pmatrix} -e_y \\ e_x \end{pmatrix}
   \qquad
   A_4 = A_5 + b\,\vec{e} - k\,\vec{n}_2

L'angle du moteur droit est l'angle de ``A5A4`` :

.. math::

   q_4 = \operatorname{atan2}(y_{A_4},\ x_{A_4} - l_0)

``atan2`` renvoie directement des angles dans ``]-π, π]``, comme demandé par la spécification.

Exemple : la configuration de référence
=======================================

En partant de la position du stylo trouvée par le modèle direct, on doit retrouver ``q1 = 90°`` et ``q4 = 65,92°`` :

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Grandeur
     - Valeur
   * - ``P`` (donné)
     - (73,44 ; 202,18) mm
   * - ``r`` et ``φ``
     - 142,56 mm et 8,47°
   * - ``D``
     - 215,11 mm
   * - ``a`` et ``h``
     - 75,19 mm et 27,31 mm
   * - ``A2`` et ``q1``
     - (0 ; 80) mm et 90,00°
   * - ``θ2`` et ``A3``
     - 50,52° et (99,83 ; 201,18) mm
   * - ``E``
     - 204,76 mm
   * - ``b`` et ``k``
     - 64,85 mm et 45,11 mm
   * - ``A4`` et ``q4``
     - (170,21 ; 72,12) mm et 65,92°

On retrouve bien les mêmes points ``A2``, ``A3`` et ``A4`` que dans le modèle direct.

.. _flipped_elbow:

Coude droit retourné, pour le vrai robot
========================================

À l'étape 4, les deux cercles se coupent en deux points : ``A4`` peut être à droite ou à gauche du vecteur ``A5→A3``.
En simulation, nous prenons le point de droite.
Sur le vrai robot, nous prenons celui de gauche, et le coude droit est alors retourné.

La raison est la zone morte des AX-12A : ces moteurs ne tournent que sur 300°, et sur notre robot les 60° inaccessibles sont juste à droite de la verticale.
En mode normal, le bras droit travaille justement dans cette zone.

.. figure:: resources/img/mode_coude_retourne.svg
   :align: center
   :width: 70%

   Les deux modes pour le même point ``P = (25 ; 140)`` mm, à l'échelle : ``q4`` vaut 56,8° en mode normal, dans la zone morte, et 189,5° avec le coude retourné.

Dans le calcul, il suffit de changer le signe devant ``k`` :

.. math::

   A_4 = A_5 + b\,\vec{e} + k\,\vec{n}_2

``A2`` et ``A3`` ne changent pas, donc ``q1`` est le même dans les deux modes.

Nous avons calculé les points atteignables dans les deux modes avec la plage réelle des moteurs.
Devant le robot, du côté de la feuille (``y`` positif), le coude retourné donne une zone de dessin plus de trois fois plus grande : on peut y tracer un cercle d'environ 65 mm de rayon, contre moins de 25 mm en mode normal.
Ce calcul ne regarde que les angles, pas les collisions possibles entre les pièces.

Ce mode s'active avec l'option ``flip_a4`` de la version Python.
Par défaut, la fonction garde le mode normal.

Implémentation
==============

Le modèle inverse suit les quatre étapes ci-dessus, avec les mêmes noms de variables, en C++ et en Python :

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_kinematics/src/kinematics.cpp
   :language: cpp
   :start-at: std::optional<JointAngles> inverseKinematics
   :end-before: }  // namespace five_bars_kinematics
   :caption: ``five_bars_kinematics/src/kinematics.cpp`` — modèle inverse en C++

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_kinematics/five_bars_kinematics/kinematics.py
   :language: python
   :pyobject: inverse_kinematics
   :caption: ``five_bars_kinematics/kinematics.py`` — modèle inverse en Python

Les tests ``D == 0`` et ``E == 0`` évitent une division par zéro quand un point est sur l'axe d'un moteur.

Vérification par les tests
==========================

Comme pour le modèle direct, les tests s'appuient sur la simulation MuJoCo :

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Test
     - Ce qu'il vérifie
   * - ``MatchesMujocoSimulation``
     - sur les 16 configurations du modèle direct, on lit le stylo dans la simulation et on retrouve les angles des moteurs à 0,001 rad près
   * - ``ReachesTargetsInSimulation``
     - 12 cibles de la zone de dessin (``x`` de 20 à 80 mm, ``y`` de 130 à 170 mm) : les angles calculés sont envoyés aux moteurs simulés, et le stylo arrive à moins de 0,5 mm de la cible
   * - ``InverseOfForwardIsIdentity``
     - le modèle inverse appliqué au résultat du modèle direct redonne les angles de départ, à 1e-9 rad près
   * - ``UnreachablePointReturnsNullopt``
     - un point de la zone de dessin a une solution, un point trop loin et le point ``A1`` n'en ont pas

Les 4 tests passent, en C++ comme en Python :

.. figure:: resources/img/tests_modele_inverse.png
   :align: center
   :width: 60%

   Tests du modèle inverse dans le conteneur Docker : 4 tests en C++ (Google Test), puis 4 en Python (unittest).
