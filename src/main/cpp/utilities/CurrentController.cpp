#include "utilities/CurrentController.h"
#include <stdexcept>

namespace curmgr {

Rule::Rule(std::string ruleName) {
	name = ruleName;
	chain.emplace_back(CONTYPE::IS, name);
}

Rule Rule::Not() const {
	Rule lrule = *this;
	lrule.chain.emplace_back(CONTYPE::NOT, "");
	
	return lrule;
}

Rule Rule::Or(Rule rhsRule) const {
	Rule lrule = *this;
	lrule.chain.emplace_back(CONTYPE::OR, rhsRule.name);

	return lrule;
}

Rule Rule::And(Rule rhsRule) const {
	Rule lrule = *this;
	lrule.chain.emplace_back(CONTYPE::AND, rhsRule.name);

	return lrule;
}

std::string Rule::GetName() {
	return name;
}

std::vector<std::pair<CONTYPE, std::string>> Rule::GetChain() {
	return chain;
}

void Rule::SetName(std::string newName) {
	name = newName;
}

void Manager::RegisterRule(Rule rule, std::function<bool()> condition) {
	if(rule.GetChain().size() != 1) {
		throw std::invalid_argument("Parameter 'Rule rule' must not be chained");
	}
	
	std::string ruleName = rule.GetName();
	if(givenRules.contains(ruleName) || givenRuleChains.contains(ruleName)) {
		throw std::invalid_argument("Parameter 'Rule rule's name: '" + ruleName + "' conflicts with another rule");
	}
	
	givenRules.emplace(rule.GetName(), condition);
}

void Manager::RegisterRuleChain(Rule ruleChain) {
	std::string chainName = ruleChain.GetName();
	std::vector<std::pair<CONTYPE, std::string>> chain = ruleChain.GetChain();
	
	if(givenRules.contains(chainName) || givenRuleChains.contains(chainName)) {
		throw std::invalid_argument("Parameter 'Rule ruleChain's name: '" + chainName + "' conflicts with another rule");
	}

	for(std::pair<CONTYPE, std::string> rule : chain) {
		if(rule.second == chainName) {
			throw std::invalid_argument("Parameter 'Rule ruleChain's name: '" + chainName + "' conflicts with a rule inside itself");
		}
	}
	
	givenRuleChains.emplace(ruleChain.GetName(), ruleChain.GetChain());
}

void Manager::RegisterConsequence(Rule rule, std::function<void()> consequence) {
    givenRCPairs.emplace(rule.GetName(), consequence);
}

void Manager::TriggerRule(std::string name, bool ignoreOthers = true) {
	; /* W.I.P! */
}

void Manager::SignalStartRegistering(SUBID subid) {
	submap[subid] = SUBINIT::OCCURING;
}

void Manager::SignalEndRegistering(SUBID subid) {
	submap[subid] = SUBINIT::FINISHED;

	bool allSubsystemsInited = true;
	for(SUBINIT sub : submap) {
		if(sub != SUBINIT::FINISHED) {
			allSubsystemsInited = false;
		}
	}

	if(allSubsystemsInited) {
		ResolveRules();
	}
}

void Manager::ResolveRules() {
	std::unordered_map<std::string, std::vector<std::string>> dag;
	

	;
}

}; /* namespace curmgr*/
