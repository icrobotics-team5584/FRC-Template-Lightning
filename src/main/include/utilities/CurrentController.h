#include <functional>
#include <string>
#include <map>


namespace curmgr {

enum class CONTYPE { IS, AND, OR, NOT };
enum SUBID {
	DRIVEBASE = 0,
	VISION = 1,
};

class Rule {
	public:
		Rule(std::string ruleName);

		Rule Not() const;
		Rule And(Rule rhsRule) const;
		Rule Or(Rule rhsRule) const;

		std::string GetName();
		std::vector<std::pair<CONTYPE, std::string>> GetChain();

		Rule SetName(std::string newName);
	private:
		std::string name;
		std::vector<std::pair<CONTYPE, std::string>> chain;
};

class Manager {
	public:
		Manager();
		static Manager& GetInstance() {
			static Manager inst;
			return inst;
		}
    	
		void RegisterRule(Rule rule, std::function<bool()> condition);
		void RegisterRuleChain(Rule ruleChain);
		void RegisterConsequence(Rule rule, std::function<void()> consequence);
		void TriggerRule(std::string name, bool ignoreOthers = true);
		void SignalStartRegistering(SUBID subid);
		void SignalEndRegistering(SUBID subid);

		private:
		using Consequence = std::function<void()>;
		using Condition = std::function<bool()>;
		using ConditionChain = std::vector<std::pair<CONTYPE, std::function<bool()>>>;
		enum class SUBINIT { NOT_STARTED, OCCURING, FINISHED };
		
		std::function<bool()> _ResolveSingularRuleChain(std::string ruleName, int depth);
		void ResolveRules();
		bool EvalCondintionChain(ConditionChain chain);

		/* subsystem map must be matching the amount of subids*/
		SUBINIT submap[2] = {
			SUBINIT::NOT_STARTED, 
			SUBINIT::NOT_STARTED
		};

		/* given things */
		std::unordered_map<std::string, Condition> givenRules; // tier 1 rules
		std::unordered_map<std::string, std::vector<std::pair<CONTYPE, std::string>>> givenRuleChains;
		std::unordered_map<std::string, std::vector<Consequence>> givenRCPairs;

		/* resolved things */
		std::unordered_map<std::string, Condition> resolvedRules;
		std::unordered_map<std::string, std::pair<Condition, std::vector<Consequence>>> resolvedRCmap;
};

}; /* curmgr */
