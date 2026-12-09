% ==========================================================
% COLOMBO COMPACTOR ROUTE FINDING SYSTEM
% CMC District 4 (Nawala / Kirulapone / Pamankada)
% Road names from: https://www.colombo.mc.gov.lk/garbage-collection.php

% ==========================================================


% ----------------------------------------------------------
% These facts can change while the program runs:
%   blocked(A,B) = the road between A and B is closed
%   skipped(X)   = place X must be avoided (option 10)
% ----------------------------------------------------------
:- dynamic blocked/2, skipped/1.


% ==========================================================
% COLLECTION WARDS (from the CMC page)
% ward(WardName, MainStreet)
% ==========================================================

ward(kirulapone, highlevel_rd).
ward(kirulapone, maya_mawatha).
ward(kirulapone, old_highlevel_rd).
ward(kirulapone, polhengoda_rd).
ward(kirulapone, baseline_rd).
ward(kirulapone, balapokuna_rd).

ward(pamankada, robert_gunawardena_mw).
ward(pamankada, stafford_mw).
ward(pamankada, pamankada_rd).
ward(pamankada, havelock_rd).

ward(kirula, nawala_rd).
ward(kirula, thimbirigasyaya_rd).
ward(kirula, fife_rd).
ward(kirula, park_road).
ward(kirula, milk_board_rd).
ward(kirula, polhengoda_rd).
ward(kirula, kirula_rd).
ward(kirula, isipathana_mw).


% ==========================================================
% ROAD NETWORK
% road(From, To, Km, RoadName)
%
% Each place is a collection point named after a CMC street.
% The Km values are ESTIMATES. Replace them with measured ones.
% ==========================================================

road(d4_depot,           pamankada_rd,        11.3,    robert_gunawardena_mw).
road(pamankada_rd,       havelock_rd,         1.6,     pamankada_rd).
road(pamankada_rd,       stafford_mw,         6.7,     stafford_mw).
road(pamankada_rd,       baseline_rd,         7.1,     baseline_rd).
road(baseline_rd,        balapokuna_rd,       7,       balapokuna_rd).
road(baseline_rd,        highlevel_rd,        18.4,    baseline_rd).
road(highlevel_rd,       polhengoda_rd,       14.2,    polhengoda_rd).
road(polhengoda_rd,      kirula_rd,           15.6,    polhengoda_rd).
road(kirula_rd,          nawala_rd,           2.5,     kirula_rd).
road(kirula_rd,          thimbirigasyaya_rd,  0.00055, kirula_rd).
road(thimbirigasyaya_rd, havelock_rd,         1.6,     thimbirigasyaya_rd).
road(kirula_rd,          nldb_milk_board_rd,  0.00065, nldb_milk_board_rd).
road(nldb_milk_board_rd, fife_rd,             1.6,     fife_rd).
road(nawala_rd,          park_road,           6.1,     nawala_rd).
road(nawala_rd,          isipathana_mw,       3.6,     isipathana_mw).

% To close a road from the start, remove the below : %
blocked(havelock_rd, thimbirigasyaya_rd).


% ==========================================================
% ROAD CONNECTION RULE
%
% connected(A, B, D) means: you can drive from A to B (D km).
% Roads work in both directions, so there are two rules.
%
% A move is NOT allowed when:
%   - that road is blocked, or
%   - the place we are moving to (B) is in the skip list.
% ==========================================================

connected(A, B, D) :-
    road(A, B, D, _),
    \+ blocked(A, B),
    \+ blocked(B, A),
    \+ skipped(B).

connected(A, B, D) :-
    road(B, A, D, _),
    \+ blocked(A, B),
    \+ blocked(B, A),
    \+ skipped(B).

% location(X) is true for every place on the map
location(X) :- road(X, _, _, _).
location(X) :- road(_, X, _, _).


% ==========================================================
% BFS (fewest road sections)
%
% Keeps a queue of paths. Each path is stored backwards
% (current place first). It always extends the oldest path,
% so it finds the route with the fewest steps.
% ==========================================================

bfs(Start, Goal, Path, Cost) :-
    bfs_queue([[Start]], Goal, ReversePath),
    reverse(ReversePath, Path),
    path_cost(Path, Cost).

% The first path in the queue ends at the goal: done
bfs_queue([[Goal|Rest]|_], Goal, [Goal|Rest]).

% Otherwise extend the first path with every possible next place
bfs_queue([[Current|Rest]|Queue], Goal, Path) :-
    findall([Next, Current|Rest],
            ( connected(Current, Next, _),
              \+ member(Next, [Current|Rest]) ),
            NewPaths),
    append(Queue, NewPaths, NewQueue),
    bfs_queue(NewQueue, Goal, Path).


% ==========================================================
% DFS (goes deep first, gives an alternative route)
%
% Follows one road as far as it can, then backs up and tries
% another. It finds A route, not always the shortest.
% ==========================================================

dfs(Start, Goal, Path, Cost) :-
    dfs_search(Start, Goal, [Start], ReversePath, 0, Cost),
    reverse(ReversePath, Path).

% Reached the goal: done
dfs_search(Goal, Goal, Path, Path, Cost, Cost).

% Otherwise move to a place we have not visited yet
dfs_search(Current, Goal, Visited, Path, CostSoFar, Cost) :-
    connected(Current, Next, D),
    \+ member(Next, Visited),
    NewCost is CostSoFar + D,
    dfs_search(Next, Goal, [Next|Visited], Path, NewCost, Cost).


% ==========================================================
% A* SEARCH (shortest distance)
%
% f(n) = g(n) + h(n)
%   g = km travelled so far
%   h = guess of km still to go
%
% Here h is always 0. A guess of 0 can never be too big, so
% A* always returns the truly shortest route. When you have
% map coordinates, replace h with the straight-line distance.
% ==========================================================

heuristic(_, _, 0).

astar(Start, Goal, Path, Cost) :-
    heuristic(Start, Goal, H),
    astar_search([H-node(Start, [Start], 0)], Goal, ReversePath, Cost),
    reverse(ReversePath, Path).

% The best (first) item in the list is the goal: done
astar_search([_-node(Goal, Path, Cost)|_], Goal, Path, Cost).

% Otherwise expand the best item and sort everything by f value
astar_search([_-node(Current, Path, G)|Open], Goal, ResultPath, Cost) :-
    findall(F-node(Next, [Next|Path], NewG),
            ( connected(Current, Next, D),
              \+ member(Next, Path),
              NewG is G + D,
              heuristic(Next, Goal, H),
              F is NewG + H ),
            Children),
    append(Open, Children, AllPaths),
    sort(AllPaths, SortedPaths),
    astar_search(SortedPaths, Goal, ResultPath, Cost).


% ==========================================================
% TOTAL DISTANCE OF A PATH
% ==========================================================

path_cost([_], 0).

path_cost([A, B|Rest], Cost) :-
    connected(A, B, D),
    path_cost([B|Rest], Remaining),
    Cost is D + Remaining.



% ==========================================================
% DISPLAY HELPERS
% ==========================================================

show_roads :-
    nl,
    write('===== DISTRICT 4 ROAD NETWORK (km are estimates) ====='),nl,
    forall(
        road(A,B,D,R),
        format('~w <-> ~w : ~w km [~w]~n',[A,B,D,R])
    ),    (blocked(A,B) ->
        format('blocked road ~w <-> ~w :',[A,B])
    ;
        write('None'),nl
    ).
 
show_wards :-
    nl,
    write('===== COLLECTION WARDS (CMC District 4) ====='),nl,
    forall(
        member(W,[kirulapone,pamankada,kirula]),
        ( findall(R,ward(W,R),Rs),
          format('~w : ~w~n',[W,Rs]) )
    ).
 
show_places :-
    nl,write('Available places:'),nl,
    setof(X,location(X),Places),
    forall(member(P,Places),format('  ~w~n',[P])).
 
show_result(Name,Path,Cost) :-
    nl,
    format('~w Route : ~w~n',[Name,Path]),
    format('Distance : ~w km~n',[Cost]).


% Run all three searches and print the results together
compare_routes(Start, Goal) :-
    nl,
    write('========== ALGORITHM COMPARISON =========='), nl,
    (   bfs(Start, Goal, BPath, BCost)
    ->  show_result('BFS', BPath, BCost)
    ;   write('BFS: No route found.'), nl
    ),
    (   dfs(Start, Goal, DPath, DCost)
    ->  show_result('DFS', DPath, DCost)
    ;   write('DFS: No route found.'), nl
    ),
    (   astar(Start, Goal, APath, ACost)
    ->  show_result('A*', APath, ACost)
    ;   write('A*: No route found.'), nl
    ).


% ==========================================================
% USER INPUT
% ==========================================================

get_locations(Start, Goal) :-
    show_places,
    nl,
    write('Start location: '),
    read(Start),
    write('Destination: '),
    read(Goal).

% Both places must exist on the map
valid(S, G) :-
    location(S),
    location(G).


% ==========================================================
% MAIN MENU
% ==========================================================

start :-
    nl,
    write('=========================================='), nl,
    write(' COLOMBO COMPACTOR ROUTE FINDING SYSTEM'), nl,
    write('   CMC DISTRICT 4 - NAWALA AREA'), nl,
    write('=========================================='), nl,
    menu.

menu :-
    repeat,
    nl,
    write(' 1. Show Road Network'), nl,
    write(' 2. Find Nearest Route'), nl,
    write(' 3. Find Alternative Route'), nl,
    write(' 4. Find Best Route'), nl,
    write(' 5. Compare Route Options'), nl,
    write(' 6. Exit'), nl,
    write(' 7. Block a Road'), nl,
    write('Choose option: '),
    read(Choice),
    once(process(Choice)),      % once = run only the first matching option
    Choice = 6, !.              % stop the menu loop only when 6 is chosen


% ---------- 1: show network ----------
process(1) :- show_roads.

% ---------- 2: BFS ----------
process(2) :-
    get_locations(S, G),
    (   valid(S, G)
    ->  (   bfs(S, G, P, C)
        ->  show_result('BFS', P, C)
        ;   write('No route found.'), nl )
    ;   write('Unknown place name.'), nl ).

% ---------- 3: DFS ----------
process(3) :-
    get_locations(S, G),
    (   valid(S, G)
    ->  (   dfs(S, G, P, C)
        ->  show_result('DFS', P, C)
        ;   write('No route found.'), nl )
    ;   write('Unknown place name.'), nl ).

% ---------- 4: A* ----------
process(4) :-
    get_locations(S, G),
    (   valid(S, G)
    ->  (   astar(S, G, P, C)
        ->  show_result('A*', P, C)
        ;   write('No route found.'), nl )
    ;   write('Unknown place name.'), nl ).

% ---------- 5: compare ----------
process(5) :-
    get_locations(S, G),
    (   valid(S, G)
    ->  compare_routes(S, G)
    ;   write('Unknown place name.'), nl ).

% ---------- 6: exit ----------
process(6) :-
    write('Program terminated.'), nl.

% ---------- 7: block a road ----------
process(7) :-
    write('Enter the two ends of the road to block.'), nl,
    get_locations(A, B),
    (   ( road(A, B, _, _) ; road(B, A, _, _) )
    ->  assertz(blocked(A, B)),
        format('Blocked: ~w <-> ~w~n', [A, B])
    ;   write('No such road.'), nl ).