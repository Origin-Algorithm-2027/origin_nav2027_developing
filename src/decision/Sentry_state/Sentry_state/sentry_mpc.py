import numpy as np
from dataclasses import dataclass
from typing import List

# --- Constants ---
POSTURE_ATTACK = 1
POSTURE_DEFENSE = 2
POSTURE_MOVE = 3

# Rule Constraints
MAX_HP = 400.0          
MAX_HEAT = 260.0        
BASE_COOLING = 30.0     
SWITCH_CD_LIMIT = 5.0   
DEGRADE_TIME_LIMIT = 180.0 
MATCH_DURATION = 420.0

ENERGY_THRESHOLDS = (
    (0, 1.25),
    (1, 1.0),
    (2, 0.5),
    (3, 0.30),
    (4, 0.15),
    (5, 0.05),
    (6, 0.01),
)

@dataclass
class SentryState:
    """
    裁判系统反馈数据 + 内部维护变量
    """
    posture: int            # Protocol 0x020D
    hp: float               # Protocol 0x0201
    heat: float             # Protocol 0x0202
    time_in_posture: float  # Internal Timer
    switch_cd: float        # Internal Timer

    def copy(self):
        return SentryState(
            self.posture,
            self.hp,
            self.heat,
            self.time_in_posture,
            self.switch_cd,
        )

@dataclass
class SentryObservation:
    """
    视觉/感知系统输入 (当前时刻)
    """
    enemy_visible: bool     # 是否看到敌人
    enemy_distance: float   # 敌人距离 (m)
    is_aim_locked: bool     # 自瞄是否锁定
    
    # 导航距离: 距离目标点(路点)的距离
    # 距离越远 -> 机动需求越高
    target_distance: float  
    
    # 强制姿heat_de态控制: 0=Auto, 1=Attack, 2=Defense, 3=Move
    # 用于特殊路段强制切换
    force_posture: int = 0

    # 裁判系统反馈剩余时间 (s)
    remaining_time: float = MATCH_DURATION

    # 剩余能量反馈 (bitmask 或 0x80)
    energy_feedback: float = 100.0

@dataclass
class PredictionInput:
    """内部转换后的预测量"""
    incoming_dps: float     
    heat_demand: float      
    mobility_demand: float  
    mobility_bias: float

"""
w_survival: 生存代价权重。血量损失越多，惩罚越大；数值越高越保守、越倾向防御。
w_missed_fire: 错失开火代价权重。想打但因为热量/冷却限制没打出的惩罚；数值越高越倾向保持输出（更偏进攻/散热姿态）。
w_mobility_risk: 机动偏好权重。距离目标远时不移动的惩罚；结合能量反馈与剩余时间调整移动倾向。
w_switch: 姿态切换惩罚。数值越高越不爱切换，行为更稳定但反应更慢。
w_degrade: 姿态弱化惩罚（维持同姿态超过 180s 的罚分）。数值越高越避免长时间停留在同一姿态。

"""
class MPCConfig:
    def __init__(
        self,
        dt: float = 0.1,
        horizon: int = 25,
        
        w_survival: float = 8.1,
        w_missed_fire: float = 8.0,
        w_mobility_risk: float = 8.0,
        w_switch: float = 1.34,
        w_degrade: float = 500.0,
        max_hp: float = MAX_HP,
        max_heat: float = MAX_HEAT,
        base_cooling: float = BASE_COOLING,
        switch_cd_limit: float = SWITCH_CD_LIMIT,
        degrade_time_limit: float = DEGRADE_TIME_LIMIT,
        match_duration: float = MATCH_DURATION,
        mobility_berserk_mult: float = 1.48,
        mobility_eco_mult: float = 0.27,


        # 热量需求滤波参数
        heat_locked_demand: float = 100.0,
        heat_visible_demand: float = 45.0,
        heat_recent_lock_demand: float = 80.0,
        heat_lock_hold_time: float = 2.0,
        heat_decay_tau: float = 2.0,
    ):
        self.dt = dt
        self.horizon = horizon
        self.w_survival = w_survival
        self.w_missed_fire = w_missed_fire
        self.w_mobility_risk = w_mobility_risk
        self.w_switch = w_switch
        self.w_degrade = w_degrade
        self.max_hp = max_hp
        self.max_heat = max_heat
        self.base_cooling = base_cooling
        self.switch_cd_limit = switch_cd_limit
        self.degrade_time_limit = degrade_time_limit
        self.match_duration = match_duration
        self.mobility_berserk_mult = mobility_berserk_mult
        self.mobility_eco_mult = mobility_eco_mult


        self.heat_locked_demand = heat_locked_demand
        self.heat_visible_demand = heat_visible_demand
        self.heat_recent_lock_demand = heat_recent_lock_demand
        self.heat_lock_hold_time = heat_lock_hold_time
        self.heat_decay_tau = heat_decay_tau



class SentryMPC:
    def __init__(self, config =  MPCConfig()):
        self.config = config
        self.last_action_costs = {
            POSTURE_ATTACK: 0.0,
            POSTURE_DEFENSE: 0.0,
            POSTURE_MOVE: 0.0,
        }
                # 新增：热量需求记忆
        self.heat_demand_memory = 0.0
        self.lock_hold_timer = 0.0
    def predict_horizon_from_obs(self, obs: SentryObservation) -> List[PredictionInput]:
        """
        核心预测器：将当前瞬时观测转换为未来N步的预测序列
        假设模型：Zero-Order Hold (假设未来一段时间环境保持不变)
        """
        # 1. 估算当前威胁度 (DPS)
        current_dps = 0.0
        if obs.enemy_visible:
            if obs.enemy_distance ==0.0:
                current_dps = 4.0
            elif obs.enemy_distance < 3.0 : # 近战
                current_dps = 40.0
            elif obs.enemy_distance < 8.0: # 中距离
                current_dps = 12.0
            else: # 远距离
                current_dps = 4.0
        
        # 2. 估算开火需求 (Heat/s)
        current_heat_demand = self._update_heat_demand(obs)
                    
        # 3. 估算机动需求 (0-1) 基于目标距离
        # 距离越远，需求越高。假设 20m 以外为满需求。
        current_mob_demand = np.clip(obs.target_distance / 20.0, 0.0, 1.0)
        # 4. 基于能量反馈与剩余时间的机动偏好
        current_mob_bias = self._mobility_bias(obs.remaining_time, obs.energy_feedback)
            
        # 生成预测序列
        predictions = []
        for _ in range(self.config.horizon):
            predictions.append(PredictionInput(
                incoming_dps=current_dps,
                heat_demand=current_heat_demand,
                mobility_demand=current_mob_demand,
                mobility_bias=current_mob_bias,
            ))
            
        return predictions

    def get_dynamics_coeffs(self, posture, time_in_posture):
        is_degraded = time_in_posture > self.config.degrade_time_limit
        
        cooling_mult = 1.0
        defense_mult = 1.0 
        
        if posture == POSTURE_ATTACK:
            cooling_mult = 2.0 if is_degraded else 3.0
            defense_mult = 1.25
        elif posture == POSTURE_DEFENSE:
            cooling_mult = 1.0 / 3.0
            defense_mult = 0.75 if is_degraded else 0.5
        elif posture == POSTURE_MOVE:
            cooling_mult = 1.0 / 3.0
            defense_mult = 1.25
            
        return cooling_mult, defense_mult

    def _mobility_bias(self, remaining_time: float, energy_feedback: int) -> float:
        time_ratio = 0.0
        if self.config.match_duration > 0.0:
            time_ratio = np.clip(
                remaining_time / self.config.match_duration,
                0.0,
                1.0,
            )
        energy_ratio = energy_feedback
        if energy_ratio >= time_ratio:
            return self.config.mobility_berserk_mult
        return self.config.mobility_eco_mult

    def _update_heat_demand(self, obs: SentryObservation) -> float:
        dt = self.config.dt

        # 1. 先根据当前观测得到原始 heat demand
        if obs.is_aim_locked:
            raw_heat_demand = self.config.heat_locked_demand
            self.lock_hold_timer = self.config.heat_lock_hold_time

        elif obs.enemy_visible:
            raw_heat_demand = self.config.heat_visible_demand
  
            # 如果刚刚锁过，即使当前 lock false，也认为仍有较高攻击需求
            if self.lock_hold_timer > 0.0:
                raw_heat_demand = max(
                    raw_heat_demand,
                    self.config.heat_recent_lock_demand
                )
                self.lock_hold_timer = max(0.0, self.lock_hold_timer - dt)

        else:
            raw_heat_demand = 0.0

            # 敌人短暂不可见，但刚刚锁过，仍然保持攻击热量需求
            if self.lock_hold_timer > 0.0:
                raw_heat_demand = self.config.heat_recent_lock_demand
                self.lock_hold_timer = max(0.0, self.lock_hold_timer - dt)
                print("heat lock",self.lock_hold_timer) 


        # 2. 上升快，下降慢
        if raw_heat_demand >= self.heat_demand_memory:
            self.heat_demand_memory = raw_heat_demand
        else:
            alpha = dt / (self.config.heat_decay_tau + dt)
            self.heat_demand_memory = (
                (1.0 - alpha) * self.heat_demand_memory
                + alpha * raw_heat_demand
            )

        return self.heat_demand_memory
    def step(self, state: SentryState, action: int, disturbance: PredictionInput):
        next_state = state.copy()
        dt = self.config.dt
        
        if action != state.posture and state.switch_cd <= 0:
            next_state.posture = action
            next_state.time_in_posture = 0.0
            next_state.switch_cd = self.config.switch_cd_limit
        else:
            next_state.posture = state.posture
            next_state.time_in_posture += dt
            next_state.switch_cd = max(0.0, state.switch_cd - dt)
            
        cool_mult, def_mult = self.get_dynamics_coeffs(
            next_state.posture, next_state.time_in_posture
        )
        
        damage = disturbance.incoming_dps * def_mult * dt
        # print(f"Posture {next_state.posture}: Incoming DPS = {disturbance.incoming_dps:.1f}, Defense Mult = {def_mult:.2f}, Damage = {damage:.1f}")
        next_state.hp = max(0.0, state.hp - damage)
        

        """
        若在当前步热量已经满，则max_fire_possible为负，actual_fire = 0
        若未满，则max_fire_possible为正，  若disturbance.heat_demand * dt > max_fire_possible，则只能打出max_fire_possible的热量，actual_fire = max_fire_possible
                                        若disturbance.heat_demand * dt < max_fire_possible，则能打出disturbance.heat_demand * dt的热量，actual_fire = disturbance.heat_demand * dt
        """
        cooling = self.config.base_cooling * cool_mult * dt
        max_fire_possible = self.config.max_heat - (state.heat - cooling)
        actual_fire = min(disturbance.heat_demand * dt, max_fire_possible)
        actual_fire = max(0.0, actual_fire)
        next_state.heat = max(0.0, state.heat + actual_fire - cooling)
        
        return next_state, actual_fire

    def get_step_cost(self, state: SentryState, next_state: SentryState, 
                      disturbance: PredictionInput, actual_fire: float):
        cost = 0.0
        hp_loss = state.hp - next_state.hp
        hp_factor = 1.0 + (self.config.max_hp / (state.hp + 1.0))
        cost += hp_loss * self.config.w_survival * hp_factor
        desired_fire = disturbance.heat_demand * self.config.dt
        missed_fire = desired_fire - actual_fire
        if missed_fire > 0.1:
            cost += missed_fire * self.config.w_missed_fire
            
        if disturbance.mobility_demand > 0.05 and next_state.posture != POSTURE_MOVE:
            cost += (
                disturbance.mobility_demand
                * self.config.w_mobility_risk
                * disturbance.mobility_bias
            )
        
        if next_state.time_in_posture > self.config.degrade_time_limit:
            cost += self.config.w_degrade
        return cost
    def solve(self, current_state: SentryState, current_obs: SentryObservation):
        """
        完全自主决策接口
        """
        # 0. 强制控制逻辑 (Force Logic)
        if current_obs.force_posture != 0:
            target = current_obs.force_posture
            if current_state.switch_cd <= 0:
                return target, 0.0
            elif current_state.posture == target:
                return target, 0.0
            else:
                return current_state.posture, 0.0

        # 1. 内部预测
        predictions = self.predict_horizon_from_obs(current_obs)
        # 2. 候选动作
        if current_state.switch_cd <= 0:
            candidates = [POSTURE_ATTACK, POSTURE_DEFENSE, POSTURE_MOVE]
        else:
            candidates = [current_state.posture]

        # 3. 逐个动作计算总代价
        action_costs = {}
        best_cost = float("inf")
        best_action = current_state.posture
        # print("==========================================================")

        for action in candidates:
            temp_state = current_state.copy()
            total_cost = 0.0
            first_step_posture = temp_state.posture
            mobility_penalty_total = 0.0
            mobility_penalty_steps = 0

            if action != current_state.posture:
                total_cost += self.config.w_switch

            for t in range(self.config.horizon):
                dist = predictions[t]
                step_action = action if t == 0 else temp_state.posture
                next_state, actual_fire = self.step(temp_state, step_action, dist)
                if t == 0:
                    first_step_posture = next_state.posture

                if dist.mobility_demand > 0.05 and next_state.posture != POSTURE_MOVE:
                    mobility_penalty_total += (
                        dist.mobility_demand
                        * self.config.w_mobility_risk
                        * dist.mobility_bias
                    )
                    mobility_penalty_steps += 1

                total_cost += self.get_step_cost(temp_state, next_state, dist, actual_fire)
                temp_state = next_state
                if temp_state.hp <= 0:
                    remaining_steps = self.config.horizon - (t + 1)
                    total_cost += 100000.0 + remaining_steps * 5000.0
                    break

            action_costs[action] = total_cost
            # print(f"Action {action}: Total Cost = {total_cost:.2f}")
            # print(f"Action {action}: mobility_demand = {predictions[0].mobility_demand:.3f}")
            if total_cost < best_cost:
                best_cost = total_cost
                best_action = action
            # print(f"BestAction {best_action}: Best Cost = {best_cost:.2f}")
        # 4. 百分比差距不大时，默认优先选择 POSTURE_MOVE
        # print("==========================================================")

        prefer_action = POSTURE_DEFENSE
        prefer_threshold = 0.02   # 2%，你可以改成 0.03 / 0.05

        if prefer_action in action_costs:
            prefer_cost = action_costs[prefer_action]

            if best_cost > 1e-6:
                relative_gap = (prefer_cost - best_cost) / best_cost
            elif abs(prefer_cost-best_cost)< self.config.w_switch+1.0:
                relative_gap = 0.0
            else:
                relative_gap = 100.0

            if relative_gap <= prefer_threshold:
                best_action = prefer_action
                best_cost = prefer_cost

        self.last_action_costs = {
            POSTURE_ATTACK: float(action_costs.get(POSTURE_ATTACK, 0.0)),
            POSTURE_DEFENSE: float(action_costs.get(POSTURE_DEFENSE, 0.0)),
            POSTURE_MOVE: float(action_costs.get(POSTURE_MOVE, 0.0)),
        }

        return best_action, best_cost
