#include "utilities/CurrentController.h"
#include <stdexcept>
#include <iostream>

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

Rule Rule::SetName(std::string newName) {
	name = newName;
	return *this;
}

Manager::Manager() { ; }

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
	
	givenRuleChains.emplace(ruleChain.GetName(), chain);
}

void Manager::RegisterConsequence(Rule rule, std::function<void()> consequence) {
	std::string ruleName = rule.GetName();

	if(!givenRCPairs.contains(ruleName)) {
		std::vector<Consequence> conseqVec = { consequence };
		givenRCPairs.emplace(ruleName, conseqVec);
	} else {
		givenRCPairs[ruleName].emplace_back(consequence);
	}
}

void Manager::TriggerRule(std::string name, bool ignoreOthers) {
	; /* W.I.P! */
}

void Manager::SignalStartRegistering(SUBID subid) {
	submap[subid] = SUBINIT::OCCURING;
	std::cout << "Starting: " << subid << std::endl;
}

void Manager::SignalEndRegistering(SUBID subid) {
	submap[subid] = SUBINIT::FINISHED;
	std::cout << "Finishing: " << subid << std::endl;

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

std::function<bool()> Manager::_ResolveSingularRuleChain(std::string ruleName, int depth) {
	// ctx varible : resolvedRules
	for(int i = 0; i < depth; i++) { std::cout << "    "; }
	std::cout << "Res'ing: " << ruleName << std::endl;

	if(resolvedRules.contains(ruleName)) { // rule already resolved
		for(int i = 0; i < depth; i++) { std::cout << "    "; }
		std::cout << "Rule: '" << ruleName << "' Already Resolved" << std::endl;
		return resolvedRules[ruleName];
	}

	// getting all the actual functions into a conchain
	ConditionChain conchain;
	auto ruleChainView = givenRuleChains[ruleName];
	for(auto ruleChainLinkView : ruleChainView) {
		auto contype = ruleChainLinkView.first;
		auto rulename = ruleChainLinkView.second;
		auto con = _ResolveSingularRuleChain(rulename, depth + 1);
		conchain.emplace_back(contype, con);
	}

	if(conchain.size() == 1) {
		return conchain[0].second;
	}

	std::function<bool()> evaledcon = [conchain]{
		bool val = false;
		for(int i = 0; i < conchain.size(); i++) {
			switch(conchain[i].first) {
			case CONTYPE::IS:
				val = conchain[i].second();
				break;
			case CONTYPE::NOT:
				val = !val;
				break;
			case CONTYPE::AND:
				val = val && conchain[i].second();
				break;
			case CONTYPE::OR:
				val = val || conchain[i].second();
				break;
			}
		}

		return val;
	};
	// converting the spec to a single condintion func

	resolvedRules.emplace(ruleName, evaledcon);
	return evaledcon;
}

void Manager::ResolveRules() {
	/* Resolve tier-1 rules, i.e. direct associations from a rule,
	 * (truth condition) to a consequence(s), (void function pointer(s)). */
	for(std::pair<std::string, Condition> rule : givenRules) {
		resolvedRCmap.emplace(rule.first, std::make_pair(rule.second, givenRCPairs[rule.first]));
	}
	resolvedRules = givenRules;

	/* Resolve rules of tier > 1 via recursion */
	for(auto givenChainData : givenRuleChains) {
		//std::cout << "Chain: " << givenChain.first;
		std::string givenChainName = givenChainData.first;

		_ResolveSingularRuleChain(givenChainName, 0);

		//std::cout << "Finished Res'ing: " << givenChainName << std::endl;
	}

}

}; /* namespace curmgr*/
