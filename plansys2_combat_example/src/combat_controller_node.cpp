// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// A side's commander, in the side's namespace with its own PlanSys2: turns what the arbiter
// says it sees into knowledge, plans, executes, and replans whenever the battle does not go as
// planned (a miss, enemies found, a zone not clear) until the goal is reached

#include <algorithm>
#include <cctype>
#include <chrono>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "kairos/plan.hpp"
#include "kairos/validate.hpp"
#include "plansys2_combat_example/Chronicle.hpp"
#include "plansys2_combat_example/World.hpp"
#include "plansys2_combat_example/msg/side_view.hpp"
#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"
#include "plansys2_pddl_parser/Utils.hpp"
#include "plansys2_planner/PlannerClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;  // NOLINT
using SideView = plansys2_combat_example::msg::SideView;

namespace
{
std::string fact(const std::string & name, const std::vector<std::string> & args)
{
  std::string ret = "(" + name;
  for (const auto & a : args) {
    ret += " " + a;
  }
  return ret + ")";
}

std::string value(const std::string & function, const std::vector<std::string> & args, double v)
{
  return "(= " + fact(function, args) + " " + std::to_string(v) + ")";
}

// The PDDL of an HDDL domain or problem: without its tasks, methods and task network, nor the
// requirements of the hierarchy (what Kairos's validator reads); PDDL as it is
std::string pddl_part(const std::string & text)
{
  static const std::vector<std::string> blocks = {
    "(:task", "(:method", "(:durative-method", "(:htn"};
  static const std::vector<std::string> requirements = {
    ":hierarchy", ":method-preconditions", ":durative-methods", ":method-constraints"};
  std::string out;
  for (size_t i = 0; i < text.size(); ) {
    if (text[i] == ';') {  // a comment, whatever parentheses it has
      const size_t end = text.find('\n', i);
      i = end == std::string::npos ? text.size() : end;
      continue;
    }
    bool skipped = false;
    for (const auto & b : blocks) {
      if (text.compare(i, b.size(), b) == 0) {
        int depth = 0;
        size_t j = i;
        for (; j < text.size(); ++j) {
          if (text[j] == ';') {
            j = std::min(text.find('\n', j), text.size() - 1);
          } else if (text[j] == '(') {
            ++depth;
          } else if (text[j] == ')' && --depth == 0) {
            break;
          }
        }
        i = j + 1;
        skipped = true;
        break;
      }
    }
    for (const auto & r : requirements) {
      if (!skipped && text.compare(i, r.size(), r) == 0 &&
        (i + r.size() == text.size() || !std::isalnum(text[i + r.size()]) &&
        text[i + r.size()] != '-'))
      {
        i += r.size();
        skipped = true;
      }
    }
    if (!skipped) {
      out += text[i++];
    }
  }
  return out;
}

// What a plan costs from a problem (its metric, the euros spent; else its makespan), checked by
// Kairos's validator; empty if it does not reach the goal from there. Of HDDL, the PDDL part:
// the plan of a hierarchical problem is valid as one of its actions
std::optional<double> cost(
  const std::string & hddl_domain, const std::string & hddl_problem,
  const plansys2_msgs::msg::Plan & plan)
{
  const std::string domain = pddl_part(hddl_domain);
  const std::string problem = pddl_part(hddl_problem);
  if (plan.items.empty()) {
    return std::nullopt;
  }
  double start = plan.items.front().time;
  for (const auto & item : plan.items) {
    start = std::min(start, static_cast<double>(item.time));
  }
  kairos::Plan steps;
  steps.temporal = true;
  for (const auto & item : plan.items) {
    std::istringstream words(item.action.substr(1, item.action.rfind(')') - 1));
    kairos::PlanStep step;
    step.time = item.time - start;  // the remaining plan goes on from now
    step.duration = item.duration;
    words >> step.name;
    for (std::string arg; words >> arg; ) {
      step.args.push_back(arg);
    }
    steps.steps.push_back(step);
  }
  std::stable_sort(
    steps.steps.begin(), steps.steps.end(),
    [](const auto & a, const auto & b) {return a.time < b.time;});
  const auto report = kairos::validate_plan(domain, problem, steps);
  if (!report.valid()) {
    return std::nullopt;
  }
  return report.metric ? *report.metric : report.makespan;
}

// Predicates that change while fighting; the rest (the map, mine) are set once
const std::set<std::string> kDynamic = {
  "at", "available", "hostile", "destroyed", "explored", "owned", "enemy_owned", "spotted"};
}  // namespace

class CombatController : public rclcpp::Node
{
public:
  CombatController()
  : rclcpp::Node("combat_controller")
  {
    std::string ns = get_namespace();
    ns.erase(0, ns.find_first_not_of('/'));  // /blue -> blue
    side_ = declare_parameter<std::string>("side", ns);
    goal_mode_ = declare_parameter<std::string>("goal", "capture");  // capture | total
    metric_ = declare_parameter<std::string>("metric", "minimize (spent)");
    max_rounds_ = declare_parameter<int>("max_rounds", 100);
    retry_period_ = declare_parameter<double>("retry_period", 5.0);  // seconds, with no plan
    better_by_ = declare_parameter<double>("better_by", 0.05);  // a new plan, cheaper by this
    assign_objectives_ = declare_parameter<bool>("assign_objectives", true);
    reconnoitre_ = declare_parameter<bool>("reconnoitre", true);
    dump_dir_ = declare_parameter<std::string>("dump_dir", "");  // problems with no plan
    // A hierarchical domain (combat.hddl): each round also gives the orders as tasks
    hddl_ = declare_parameter<bool>("hddl", false);
    chronicle_ = std::make_unique<plansys2_combat_example::Chronicle>(
      get_logger(), side_, declare_parameter<bool>("colors", true));

    view_sub_ = create_subscription<SideView>(
      "/combat/" + side_ + "/view", rclcpp::QoS(1).transient_local().reliable(),
      [this](SideView::SharedPtr msg) {view_ = msg; new_view_ = true;});
  }

  void init()
  {
    domain_client_ = std::make_shared<plansys2::DomainExpertClient>(*this);
    problem_client_ = std::make_shared<plansys2::ProblemExpertClient>(*this);
    planner_client_ = std::make_shared<plansys2::PlannerClient>(*this);
    executor_client_ = std::make_shared<plansys2::ExecutorClient>(*this);
  }

  // Runs in a loop: knowledge from the arbiter, and a new round whenever a plan ends
  void step()
  {
    if (finished_ || !view_) {
      return;
    }
    if (round_ == 0 && !executing_ && !waiting_ && !settling_) {
      // PlanSys2 may still be starting: wait until its problem expert answers
      if (!problem_client_->addInstance(plansys2::Instance(view_->zones.front(), "zone"))) {
        if (++waiting_expert_ > 75) {  // 15 s at 5 Hz
          RCLCPP_ERROR(get_logger(), "[%s] no problem expert", side_.c_str());
          finished_ = true;
        }
        return;
      }
      // The first view: what our side knows at the start
      if (!setup()) {
        RCLCPP_ERROR(get_logger(), "[%s] the problem expert rejected our knowledge", side_.c_str());
        finished_ = true;
        return;
      }
      new_view_ = false;
      next_round();
      return;
    }

    // The arbiter says the battle is over
    if (!view_->winner.empty() || view_->draw) {
      if (executing_) {
        executor_client_->cancel_plan_execution();
      }
      const std::string result =
        view_->draw ? "DRAW" : view_->winner == side_ ? "VICTORY" : "DEFEAT";
      chronicle_->announce(
        "[" + side_ + "] " + result + " after " + std::to_string(round_) + " rounds");
      battle_over_ = true;
      finished_ = true;
      return;
    }

    if (new_view_) {
      // While executing, only what we see of the world: our robots are the executor's
      new_view_ = false;
      news_ = true;
      reconcile(false);
      // A threat the plan did not count on: maybe there is a better plan now
      if (executing_) {
        for (const auto & t : threats()) {
          if (!planned_threats_.count(t)) {
            chronicle_->tell("[" + side_ + "] news: " + t + ", is there a better plan?");
            reconsider();
            break;
          }
        }
      }
    }

    // A plan given up: once the executor has taken back what it began, the next round
    if (settling_) {
      if (now() >= settled_at_) {
        settling_ = false;
        end_round("cancelled");
      }
      return;
    }

    // No plan last time: try again with news from the arbiter, or after a while
    if (waiting_) {
      if (news_ || now() >= retry_at_) {
        news_ = false;
        reconcile(true);
        next_round();
      }
      return;
    }

    if (executor_client_->execute_and_check_plan()) {
      return;
    }
    auto result = executor_client_->getResult();
    if (result.has_value() &&
      result.value().result == plansys2_msgs::action::ExecutePlan::Result::PREEMPT)
    {
      return;  // the plan that replaced it goes on
    }
    const bool success = result.has_value() &&
      result.value().result == plansys2_msgs::action::ExecutePlan::Result::SUCCESS;
    end_round(success ? "done" : "failed");
  }

  // The plan is over (or given up): the problem as the view says, and the next round. A cancel
  // is not waited for: the result of a plan that had already ended would never come
  void end_round(const char * how)
  {
    executing_ = false;
    chronicle_->tell(
      "[" + side_ + "] round " + std::to_string(round_) + " " + how + ": planning again");
    reconcile(true);
    next_round();
  }

  void give_up_plan(const char * why)
  {
    chronicle_->tell("[" + side_ + "] " + why);
    executor_client_->cancel_plan_execution();
    // The executor takes back what the cancelled actions began: only then the view rules
    executing_ = false;
    settling_ = true;
    settled_at_ = now() + rclcpp::Duration::from_seconds(1.0);
  }

  bool finished() const {return finished_;}
  bool battle_over() const {return battle_over_;}

private:
  // The map and our army, set once
  bool setup()
  {
    const auto & v = *view_;
    bool ok = true;
    for (const auto & z : v.zones) {
      ok = add_instance(z, "zone") && ok;
    }
    for (size_t i = 0; i < v.connection_from.size(); i++) {
      const std::vector<std::string> ab = {v.connection_from[i], v.connection_to[i]};
      ok = add(fact("connected", ab)) && ok;
      ok = set_function(value("distance", ab, v.connection_distance[i])) && ok;
    }
    for (const auto & z : v.control_points) {
      ok = add(fact("control_point", {z})) && ok;
    }
    if (!v.base.empty()) {
      ok = add(fact("base", {v.base})) && ok;
    }
    ok = set_function("(= (spent) 0)") && ok;
    for (const auto & r : v.robots) {
      const auto & k = plansys2_combat_example::World::kinds().at(r.type);
      ok = add_instance(r.name, r.type) && ok;
      ok = add(fact("mine", {r.name})) && ok;
      for (const auto & [f, x] : std::vector<std::pair<std::string, double>>{
        {"value", k.value}, {"op_cost", k.op_cost}, {"shot_cost", k.shot_cost}})
      {
        ok = set_function(value(f, {r.name}, x)) && ok;
      }
      if (k.speed > 0.0) {
        ok = set_function(value("speed", {r.name}, k.speed)) && ok;
      }
    }
    ok = reconcile(true) && ok;
    if (!problem_client_->setMetric(plansys2::Metric(metric_))) {
      RCLCPP_WARN(get_logger(), "Metric [%s] not accepted, planning without it", metric_.c_str());
    }
    return ok;
  }

  // Makes the problem match the view. Between rounds, all of it; while a plan runs, only the
  // enemies, the zones explored and who holds them (the executor keeps our robots)
  bool reconcile(bool between_rounds)
  {
    const auto & v = *view_;
    std::set<std::string> enemies;
    for (const auto & e : v.enemies) {
      enemies.insert(e.name);
    }
    auto in_scope = [&](const std::string & name, const std::vector<std::string> & args) {
        if (between_rounds) {
          return kDynamic.count(name) > 0;
        }
        if (name == "at") {
          return !args.empty() && enemies.count(args[0]) > 0;
        }
        return name == "hostile" || name == "destroyed" || name == "explored" ||
               name == "owned" || name == "enemy_owned";
      };

    // What the view says
    std::set<std::string> wanted;
    bool ok = true;
    if (between_rounds) {
      for (const auto & r : v.robots) {
        if (!r.alive) {
          if (lost_.insert(r.name).second) {
            chronicle_->tell("[" + side_ + "] has lost " + r.name);
            problem_client_->removeInstance(plansys2::Instance(r.name, r.type));
          }
          continue;
        }
        wanted.insert(fact("at", {r.name, r.zone}));
        wanted.insert(fact("available", {r.name}));
        ok = set_function(value("ammo", {r.name}, r.ammo)) && ok;
        if (r.type == "drone") {
          ok = set_function(value("battery", {r.name}, r.battery)) && ok;
        }
      }
    }
    for (const auto & e : v.enemies) {
      if (seen_.insert(e.name).second) {
        RCLCPP_INFO(
          get_logger(), "[%s] enemy %s (%s) in %s", side_.c_str(), e.name.c_str(),
          e.type.c_str(), e.zone.c_str());
        ok = add_instance(e.name, e.type) && ok;
      }
      wanted.insert(fact("hostile", {e.name}));
      if (!e.alive) {
        wanted.insert(fact("destroyed", {e.name}));
      } else if (!e.zone.empty()) {  // where we last saw it, unless we know it left
        wanted.insert(fact("at", {e.name, e.zone}));
      }
    }
    for (const auto & z : v.explored) {
      wanted.insert(fact("explored", {z}));
    }
    for (const auto & z : v.owned) {
      wanted.insert(fact("owned", {z}));
    }
    for (const auto & z : v.enemy_owned) {
      wanted.insert(fact("enemy_owned", {z}));
    }

    // What the problem has: out what is stale, in what is missing
    std::set<std::string> have;
    for (const auto & p : problem_client_->getPredicates()) {
      std::vector<std::string> args;
      for (const auto & a : p.parameters) {
        args.push_back(a.name);
      }
      if (!in_scope(p.name, args)) {
        continue;
      }
      const auto f = fact(p.name, args);
      if (wanted.count(f)) {
        have.insert(f);
      } else {
        problem_client_->removePredicate(p);
      }
    }
    for (const auto & f : wanted) {
      if (!have.count(f)) {
        ok = add(f) && ok;
      }
    }
    return ok;
  }

  // With what we know now: a plan from the state of now, against what is left of the running one.
  // The new plan replaces it if the running one no longer reaches the goal or the new one is
  // cheaper; the actions in both go on
  void reconsider()
  {
    const auto domain = domain_client_->getDomain();
    const auto problem = executor_client_->get_replanning_problem();
    const auto remaining = executor_client_->get_remaining_plan();
    if (!problem || !remaining) {
      // The plan is starting or has just ended: its result says which. The threats stay new,
      // to look again with the next news
      return;
    }
    planned_threats_ = threats();
    const auto current = cost(domain, *problem, *remaining);
    const auto plan = planner_client_->getPlan(domain, *problem);
    const auto better = plan ? cost(domain, *problem, *plan) : std::nullopt;

    auto text = [](const std::optional<double> & c) {
        return c ? std::to_string(static_cast<int>(*c)) + " EUR" : std::string("none valid");
      };
    if (better && (!current || *better < *current * (1.0 - better_by_))) {
      chronicle_->tell(
        "[" + side_ + "] changes to a better plan: " + text(better) + " instead of " +
        text(current));
      log_plan(*plan);
      if (!executor_client_->start_plan_execution(*plan)) {
        give_up_plan("the executor did not take the better plan");
      }
    } else if (!current) {
      give_up_plan("the plan no longer works, and no other");
    } else {
      chronicle_->tell(
        "[" + side_ + "] keeps its plan (" + text(current) + "); " +
        (better ? "a new one, " + text(better) + ", is not enough better" : "no other works"));
    }
  }

  void log_plan(const plansys2_msgs::msg::Plan & plan)
  {
    for (const auto & item : plan.items) {
      RCLCPP_INFO(get_logger(), "  %7.2f: %s [%.2f]", item.time, item.action.c_str(),
        item.duration);
    }
  }

  // Plans and executes towards the goal; without a plan, waits to try again
  void next_round()
  {
    waiting_ = false;
    if (round_ >= max_rounds_) {
      RCLCPP_ERROR(get_logger(), "[%s] gave up after %d rounds", side_.c_str(), max_rounds_);
      finished_ = true;
      return;
    }

    const auto goal = can_capture() ? make_goal() : fight_on_goal();
    if (!problem_client_->setGoal(goal)) {
      RCLCPP_ERROR(get_logger(), "Goal not accepted: %s", parser::pddl::toString(goal).c_str());
      finished_ = true;
      return;
    }
    if (hddl_ && !set_tasks()) {
      RCLCPP_ERROR(
        get_logger(), "Task network not accepted: %s",
        parser::pddl::toString(network()).c_str());
      finished_ = true;
      return;
    }

    std::optional<plansys2_msgs::msg::Plan> plan;
    if (!problem_client_->isGoalSatisfied(goal)) {
      const auto problem = problem_client_->getProblem();
      plan = planner_client_->getPlan(domain_client_->getDomain(), problem);
      if (!plan && !dump_dir_.empty()) {  // to study it with the planner alone
        std::ofstream(dump_dir_ + "/" + side_ + "_" + std::to_string(++dumps_) + ".pddl") <<
          problem;
      }
    }
    if (!plan.has_value() || plan->items.empty()) {
      // The goal holds (the arbiter will say so) or there is no way now: wait and look again
      waiting_ = true;
      retry_at_ = now() + rclcpp::Duration::from_seconds(retry_period_);
      return;
    }

    round_++;
    chronicle_->tell(
      "[" + side_ + "] round " + std::to_string(round_) + ": a plan of " +
      std::to_string(plan->items.size()) + " actions" + orders_);
    log_plan(*plan);
    planned_threats_ = threats();
    if (!executor_client_->start_plan_execution(plan.value())) {
      RCLCPP_ERROR(get_logger(), "[%s] the executor did not start the plan", side_.c_str());
      waiting_ = true;
      retry_at_ = now() + rclcpp::Duration::from_seconds(retry_period_);
      return;
    }
    executing_ = true;
  }

  // Enemies alive where we know they are, and zones the enemy holds
  std::set<std::string> threats() const
  {
    std::set<std::string> ret;
    for (const auto & e : view_->enemies) {
      if (e.alive && !e.zone.empty()) {
        ret.insert(e.name + "@" + e.zone);
      }
    }
    for (const auto & z : view_->enemy_owned) {
      ret.insert("enemy_owned " + z);
    }
    return ret;
  }

  // Every control point ours; with "total", also every enemy on the ground we know destroyed. As
  // a commander would, each point still to take goes to the nearest free infantry, which ends
  // there: the planner then shares the work among the army instead of sending one robot
  // everywhere
  plansys2::Goal make_goal()
  {
    std::string goal = "(and";
    orders_.clear();
    tasks_.clear();
    // A point an enemy tank guards cannot be entered by infantry: first, the tank destroyed
    const auto blocked = assign_objectives_ ? guarded() : std::map<std::string, std::string>{};
    std::vector<std::string> to_take;  // control points still to take, as tasks
    const std::set<std::string> ours(view_->owned.begin(), view_->owned.end());
    for (const auto & z : view_->control_points) {
      auto tank = blocked.find(z);
      if (tank == blocked.end()) {
        goal += " (owned " + z + ")";
        if (!ours.count(z)) {
          to_take.push_back(z);
        }
      } else {
        goal += " (destroyed " + tank->second + ")";
        tasks_.push_back("(destroy_enemy " + tank->second + ")");
        orders_ += (orders_.empty() ? "; orders: " : ", ") + std::string("destroy ") +
          tank->second + " in " + z;
      }
    }
    std::map<std::string, std::string> taker;  // control point, the infantry ordered to it
    if (assign_objectives_) {
      const auto given = orders(blocked);
      for (const auto & [robot, zone] : given.objectives) {
        goal += " (at " + robot + " " + zone + ")";
        orders_ += (orders_.empty() ? "; orders: " : ", ") + robot + " to " + zone;
        taker[zone] = robot;
      }
      for (const auto & zone : given.reconnoitre) {
        goal += " (explored " + zone + ")";
        tasks_.push_back("(reconnoitre " + zone + ")");
      }
      if (!given.reconnoitre.empty()) {
        orders_ += "; reconnoitre " + std::to_string(given.reconnoitre.size()) + " zones";
      }
      // Tanks on a control point hold it: the enemy has to destroy them to take it
      const std::set<std::string> points(
        view_->control_points.begin(), view_->control_points.end());
      for (const auto & r : view_->robots) {
        if (r.alive && r.type == "tank" && points.count(r.zone)) {
          goal += " (at " + r.name + " " + r.zone + ")";
          tasks_.push_back("(hold " + r.name + " " + r.zone + ")");
          orders_ += (orders_.empty() ? "; orders: " : ", ") + r.name + " holds " + r.zone;
        }
      }
    }
    // Each point to take, by the infantry ordered to it, or by any
    for (const auto & z : to_take) {
      auto robot = taker.find(z);
      tasks_.push_back(
        robot == taker.end() ? "(capture_point " + z + ")" : "(take " + robot->second + " " + z +
        ")");
    }
    if (goal_mode_ == "total") {
      for (const auto & e : view_->enemies) {
        if (e.type == "drone") {
          continue;  // nothing on the ground can hit a drone
        }
        goal += " (destroyed " + e.name + ")";
        if (e.alive && !e.zone.empty()) {
          tasks_.push_back("(destroy_enemy " + e.name + ")");
        }
      }
    }
    return plansys2::Goal(goal + ")");
  }

  // The orders of the round as an initial task network, none ordered: each to do at once
  plansys2::TaskNetwork network() const
  {
    plansys2::TaskNetwork orders;
    for (const auto & task : tasks_) {
      orders.add(task);
    }
    return orders;
  }

  // The task network for the planner, as the goal: the problem expert keeps it
  bool set_tasks() {return problem_client_->setTaskNetwork(network());}

  // With no infantry left, no point can be taken: what is left fights on, to win by destroying
  // every enemy it knows of
  bool can_capture() const
  {
    for (const auto & r : view_->robots) {
      if (r.alive && r.type == "infantry") {
        return true;
      }
    }
    return false;
  }

  plansys2::Goal fight_on_goal()
  {
    std::string goal;
    tasks_.clear();
    for (const auto & e : view_->enemies) {
      // Nothing on the ground can hit a drone: a goal of destroying one has no plan
      if (e.alive && !e.zone.empty() && e.type != "drone") {
        goal += " (destroyed " + e.name + ")";
        tasks_.push_back("(destroy_enemy " + e.name + ")");
      }
    }
    if (goal.empty()) {
      return make_goal();  // no enemy where we know: wait for news
    }
    orders_ = "; no infantry left: destroy every enemy known on the ground";
    return plansys2::Goal("(and" + goal + ")");
  }

  // Control points an enemy tank we know of is in, and that tank
  std::map<std::string, std::string> guarded() const
  {
    const std::set<std::string> points(
      view_->control_points.begin(), view_->control_points.end());
    std::map<std::string, std::string> ret;
    for (const auto & e : view_->enemies) {
      if (e.alive && e.type == "tank" && points.count(e.zone)) {
        ret.emplace(e.zone, e.name);
      }
    }
    return ret;
  }

  // The orders of a round: the infantry that takes each control point not ours yet, and the
  // zones to reconnoitre on their ways
  struct Orders
  {
    std::vector<std::pair<std::string, std::string>> objectives;  // infantry, control point
    std::set<std::string> reconnoitre;                             // zones to explore
  };

  // Each control point not ours yet goes to the nearest free infantry (roads away). The
  // unexplored zones on its way are to be explored first, as many as the drones' battery
  // allows: surveying costs far less than walking blind into a zone, but asking for more makes
  // a plan of trips to recharge that the planner may not find in time
  Orders orders(const std::map<std::string, std::string> & blocked) const
  {
    std::map<std::string, std::vector<std::string>> roads;
    for (size_t i = 0; i < view_->connection_from.size(); i++) {
      roads[view_->connection_from[i]].push_back(view_->connection_to[i]);
    }
    // From a zone: the zone each other one is reached from, on a shortest way
    auto ways_from = [&roads](const std::string & start) {
        std::map<std::string, std::string> from = {{start, ""}};
        std::vector<std::string> queue = {start};
        for (size_t i = 0; i < queue.size(); i++) {
          for (const auto & next : roads[queue[i]]) {
            if (from.emplace(next, queue[i]).second) {
              queue.push_back(next);
            }
          }
        }
        return from;
      };
    auto way = [](const std::map<std::string, std::string> & from, std::string zone) {
        std::vector<std::string> ret;
        for (; from.count(zone) && !from.at(zone).empty(); zone = from.at(zone)) {
          ret.push_back(zone);
        }
        return ret;  // from the goal back, without the start
      };

    std::map<std::string, std::map<std::string, std::string>> free;  // infantry -> its ways
    // What the drones can survey with the battery they have: a flight and a survey each zone
    int surveys = 0;
    for (const auto & r : view_->robots) {
      if (r.alive && r.type == "infantry") {
        free[r.name] = ways_from(r.zone);
      }
      if (r.alive && r.type == "drone") {
        surveys += static_cast<int>(r.battery / 15.0);
      }
    }
    const std::set<std::string> owned(view_->owned.begin(), view_->owned.end());
    const std::set<std::string> explored(view_->explored.begin(), view_->explored.end());
    Orders ret;
    for (const auto & z : view_->control_points) {
      if (owned.count(z) || blocked.count(z) || free.empty()) {
        continue;
      }
      auto best = free.end();
      size_t best_length = 0;
      for (auto it = free.begin(); it != free.end(); ++it) {
        if (it->second.count(z) &&
          (best == free.end() || way(it->second, z).size() < best_length))
        {
          best = it;
          best_length = way(it->second, z).size();
        }
      }
      if (best == free.end()) {
        continue;
      }
      ret.objectives.emplace_back(best->first, z);
      if (reconnoitre_) {
        // Nearest first: the way comes from the goal back
        auto on_way = way(best->second, z);
        for (auto it = on_way.rbegin(); it != on_way.rend(); ++it) {
          if (!explored.count(*it) && !ret.reconnoitre.count(*it) &&
            static_cast<int>(ret.reconnoitre.size()) < surveys)
          {
            ret.reconnoitre.insert(*it);
          }
        }
      }
      free.erase(best);
    }
    return ret;
  }

  bool add(const std::string & p)
  {
    return logged(problem_client_->addPredicate(plansys2::Predicate(p)), p);
  }

  bool add_instance(const std::string & name, const std::string & type)
  {
    return logged(problem_client_->addInstance(plansys2::Instance(name, type)),
      name + " - " + type);
  }

  bool set_function(const std::string & f)
  {
    return logged(problem_client_->addFunction(plansys2::Function(f)), f);
  }

  bool logged(bool ok, const std::string & what)
  {
    if (!ok) {
      RCLCPP_ERROR(get_logger(), "[%s] not accepted: %s", side_.c_str(), what.c_str());
    }
    return ok;
  }

  std::string side_;
  std::string goal_mode_;
  std::string metric_;
  int max_rounds_;
  int round_ = 0;
  int waiting_expert_ = 0;
  bool executing_ = false;
  bool waiting_ = false;  // for retry_at_, after a round with no plan
  bool news_ = false;     // the view changed since the last plan
  bool settling_ = false;  // a plan given up, for settled_at_
  rclcpp::Time settled_at_;
  rclcpp::Time retry_at_;
  double retry_period_;
  double better_by_;
  bool assign_objectives_;
  bool reconnoitre_;
  std::string dump_dir_;
  int dumps_ = 0;
  std::string orders_;  // the objectives of the last goal, to tell
  bool hddl_ = false;              // combat.hddl: the orders also as an initial task network
  std::vector<std::string> tasks_;  // the orders of the last goal, as tasks
  std::unique_ptr<plansys2_combat_example::Chronicle> chronicle_;
  bool battle_over_ = false;
  bool finished_ = false;

  rclcpp::Subscription<SideView>::SharedPtr view_sub_;
  SideView::SharedPtr view_;
  bool new_view_ = false;
  std::set<std::string> planned_threats_;  // what the running plan was made with
  std::set<std::string> seen_;   // enemies already in the problem
  std::set<std::string> lost_;   // our robots destroyed

  std::shared_ptr<plansys2::DomainExpertClient> domain_client_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_client_;
  std::shared_ptr<plansys2::PlannerClient> planner_client_;
  std::shared_ptr<plansys2::ExecutorClient> executor_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CombatController>();
  node->init();

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  rclcpp::Rate rate(5);
  while (rclcpp::ok() && !node->finished()) {
    exec.spin_some();
    node->step();
    rate.sleep();
  }

  rclcpp::shutdown();
  // A test tells by it whether the battle came to an end
  return node->battle_over() ? 0 : 1;
}
