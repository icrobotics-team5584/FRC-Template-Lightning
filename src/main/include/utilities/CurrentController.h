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
	public :
		Rule(std::string ruleName);

		Rule Not() const;
		Rule And(Rule rhsRule) const;
		Rule Or(Rule rhsRule) const;

		std::string GetName();
		std::vector<std::pair<CONTYPE, std::string>> GetChain();

		void SetName(std::string newName);
	private:
		std::string name;
		std::vector<std::pair<CONTYPE, std::string>> chain;
};

class Manager {
	public:
		void RegisterRule(Rule rule, std::function<bool()> condition);
		void RegisterRuleChain(Rule ruleChain);
		void RegisterConsequence(Rule rule, std::function<void()> consequence);
		void TriggerRule(std::string name, bool ignoreOthers = true);
		void SignalStartRegistering(SUBID subid);
		void SignalEndRegistering(SUBID subid);
		
	private:
		enum class SUBINIT { NOT_STARTED, OCCURING, FINISHED };

		void ResolveRuleDescriptions();`
		std::function<bool()> RuleChainToFunction(std::vector<std::pair<CONTYPE, std::function<bool()>>> chain);
		bool EvalRuleChain(std::vector<std::pair<CONTYPE, std::function<bool()>>> chain);

		/* subsystem map must be matching the amount of subids*/
		SUBINIT submap[2] = {
			SUBINIT::NOT_STARTED, 
			SUBINIT::NOT_STARTED
		};

		/* given things */
		std::map<std::string, std::function<bool()>> givenRules;
		std::map<std::string, std::vector<std::pair<CONTYPE, std::string>>> givenRuleChains;
		std::multimap<std::string, std::function<void()>> givenRCPairs;

		/* resolved things */
		std::map<std::string, std::pair<std::function<bool()>, std::vector<std::function<void()>>>> resolvedRCmap;
};

}; /* curmgr */
