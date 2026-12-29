步態控制 (Walking Control)
---------------------------
.. currentmodule:: API

.. automethod:: API.sendBodyAutoCmd
.. automethod:: API.sendbodyAuto
.. automethod:: API.sendContinuousValue
.. automethod:: API.sendGaitParameter
.. automethod:: API.sendPostureParameter

RL policy 走路 (RL Walking)
---------------------------
由 RL policy 控制（``base`` 是腿，有些 policy 會連手和腰一起控制）。順序：``policyOn`` → ``waitPolicyReady`` → ``sendVelocity`` → ``sendbodyAuto(1)`` →
``sendbodyAuto(0)`` → ``policyOff`` → ``waitStand``。完整範例在 ``strategy/rl_test/rl_test.py``。

.. automethod:: API.policyOn
.. automethod:: API.waitPolicyReady
.. automethod:: API.sendVelocity
.. automethod:: API.waitPolicyDone
.. automethod:: API.policyOff
.. automethod:: API.waitStand
.. automethod:: API.isPolicyStable
