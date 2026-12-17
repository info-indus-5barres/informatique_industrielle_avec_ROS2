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

.. Modèle géométrique inverse : section à ajouter avec les Issues 5 et 6
