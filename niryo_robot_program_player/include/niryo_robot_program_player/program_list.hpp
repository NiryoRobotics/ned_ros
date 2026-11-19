/*
program_list.hpp
Copyright (C) 2026 Niryo
All rights reserved.

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http:// www.gnu.org/licenses/>.
*/

#ifndef NIRYO_ROBOT_PROGRAM_PLAYER_PROGRAM_LIST_HPP
#define NIRYO_ROBOT_PROGRAM_PLAYER_PROGRAM_LIST_HPP

// stl
#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// icu
#include <unicode/coll.h>
#include <unicode/stringpiece.h>

namespace niryo_robot_program_player
{
/**
 * @brief Programs shown by the program player, as (program id, program name) pairs in display order
 */
using ProgramList = std::vector<std::pair<std::string, std::string>>;

/**
 * @brief Program as received from the programs manager, with the fields used to sort it
 */
struct ProgramEntry
{
  std::string id;
  std::string name;
  std::string saved_at;
};

/**
 * @brief Sorts the programs in display order
 * @details By name with the French ICU collation (case and accents ignored first, numbers compared by value,
 *          uppercase first), then the most recently saved first, then by id. saved_at is compared as text,
 *          which orders ISO 8601 timestamps chronologically. Names are compared byte by byte if the
 *          collator cannot be created
 */
inline ProgramList sortProgramsByName(std::vector<ProgramEntry> programs)
{
  UErrorCode status = U_ZERO_ERROR;
  std::unique_ptr<icu::Collator> collator(icu::Collator::createInstance(icu::Locale::getFrench(), status));
  if (collator)
  {
    collator->setAttribute(UCOL_NUMERIC_COLLATION, UCOL_ON, status);
    collator->setAttribute(UCOL_CASE_FIRST, UCOL_UPPER_FIRST, status);
  }
  if (U_FAILURE(status))
    collator.reset();

  auto compare_names = [&collator](const std::string& a, const std::string& b) {
    if (!collator)
      return a.compare(b);
    UErrorCode compare_status = U_ZERO_ERROR;
    return static_cast<int>(collator->compareUTF8(icu::StringPiece(a), icu::StringPiece(b), compare_status));
  };

  std::sort(programs.begin(), programs.end(), [&compare_names](const ProgramEntry& a, const ProgramEntry& b) {
    int by_name = compare_names(a.name, b.name);
    if (by_name != 0)
      return by_name < 0;
    if (a.saved_at != b.saved_at)
      return a.saved_at > b.saved_at;
    return a.id < b.id;
  });

  ProgramList program_list;
  program_list.reserve(programs.size());
  for (auto& program : programs)
    program_list.emplace_back(std::move(program.id), std::move(program.name));
  return program_list;
}

/**
 * @brief Finds a program by id
 * @return an iterator to the program, or program_list.cend() if it is not in the list
 */
inline ProgramList::const_iterator findProgram(const ProgramList& program_list, const std::string& program_id)
{
  return std::find_if(program_list.cbegin(), program_list.cend(),
                      [&program_id](const ProgramList::value_type& program) { return program.first == program_id; });
}

}  // namespace niryo_robot_program_player

#endif  // NIRYO_ROBOT_PROGRAM_PLAYER_PROGRAM_LIST_HPP
