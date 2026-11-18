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
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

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

namespace detail
{
/**
 * @brief One unit of a program name: a run of digits, or a single character
 */
struct NameToken
{
  bool is_number{ false };
  std::string digits;  ///< number without its leading zeros
  std::size_t leading_zeros{ 0 };
  uint32_t base{ 0 };  ///< lowercase base letter, or the code point when it has none
  bool is_upper{ false };
  bool is_accented{ false };
};

struct AccentedLetter
{
  uint32_t code_point;
  char base;  ///< keeps the case of the accented letter
};

// Safeguard folding of the accented Latin letters to their base letter, so that "école" sorts with "ecole".
// It is not a full Unicode collation: characters outside this table (ligatures such as œ or æ, other scripts)
// keep their code point and sort after the letters. This is the simplest way found to sort accented names
// without depending on a locale-aware library.
constexpr AccentedLetter ACCENTED_LETTERS[] = {
  { 0xC0, 'A' }, { 0xC1, 'A' }, { 0xC2, 'A' }, { 0xC3, 'A' }, { 0xC4, 'A' }, { 0xC5, 'A' }, { 0xC7, 'C' },
  { 0xC8, 'E' }, { 0xC9, 'E' }, { 0xCA, 'E' }, { 0xCB, 'E' }, { 0xCC, 'I' }, { 0xCD, 'I' }, { 0xCE, 'I' },
  { 0xCF, 'I' }, { 0xD1, 'N' }, { 0xD2, 'O' }, { 0xD3, 'O' }, { 0xD4, 'O' }, { 0xD5, 'O' }, { 0xD6, 'O' },
  { 0xD8, 'O' }, { 0xD9, 'U' }, { 0xDA, 'U' }, { 0xDB, 'U' }, { 0xDC, 'U' }, { 0xDD, 'Y' }, { 0xE0, 'a' },
  { 0xE1, 'a' }, { 0xE2, 'a' }, { 0xE3, 'a' }, { 0xE4, 'a' }, { 0xE5, 'a' }, { 0xE7, 'c' }, { 0xE8, 'e' },
  { 0xE9, 'e' }, { 0xEA, 'e' }, { 0xEB, 'e' }, { 0xEC, 'i' }, { 0xED, 'i' }, { 0xEE, 'i' }, { 0xEF, 'i' },
  { 0xF1, 'n' }, { 0xF2, 'o' }, { 0xF3, 'o' }, { 0xF4, 'o' }, { 0xF5, 'o' }, { 0xF6, 'o' }, { 0xF8, 'o' },
  { 0xF9, 'u' }, { 0xFA, 'u' }, { 0xFB, 'u' }, { 0xFC, 'u' }, { 0xFD, 'y' }, { 0xFF, 'y' }, { 0x178, 'Y' },
};

/**
 * @brief Decodes the UTF-8 code point starting at @p pos and moves @p pos past it
 * @details An invalid or truncated sequence yields its first byte as the code point
 */
inline uint32_t nextCodePoint(const std::string& text, std::size_t& pos)
{
  auto byte = [&text](std::size_t i) { return static_cast<uint8_t>(text[i]); };
  uint8_t lead = byte(pos);

  std::size_t length = 1;
  uint32_t code_point = lead;
  if ((lead & 0xE0) == 0xC0)
  {
    length = 2;
    code_point = lead & 0x1F;
  }
  else if ((lead & 0xF0) == 0xE0)
  {
    length = 3;
    code_point = lead & 0x0F;
  }
  else if ((lead & 0xF8) == 0xF0)
  {
    length = 4;
    code_point = lead & 0x07;
  }

  if (length == 1 || pos + length > text.size())
  {
    ++pos;
    return lead;
  }

  for (std::size_t i = 1; i < length; ++i)
  {
    if ((byte(pos + i) & 0xC0) != 0x80)
    {
      ++pos;
      return lead;
    }
    code_point = (code_point << 6) | (byte(pos + i) & 0x3F);
  }

  pos += length;
  return code_point;
}

inline NameToken characterToken(uint32_t code_point)
{
  NameToken token;
  token.base = code_point;

  char letter = 0;
  if ((code_point >= 'A' && code_point <= 'Z') || (code_point >= 'a' && code_point <= 'z'))
  {
    letter = static_cast<char>(code_point);
  }
  else
  {
    for (const auto& accented : ACCENTED_LETTERS)
    {
      if (accented.code_point == code_point)
      {
        letter = accented.base;
        token.is_accented = true;
        break;
      }
    }
  }

  if (letter != 0)
  {
    token.is_upper = letter >= 'A' && letter <= 'Z';
    token.base = static_cast<uint32_t>(token.is_upper ? letter - 'A' + 'a' : letter);
  }
  return token;
}

/**
 * @brief Splits a name into runs of digits and single characters
 */
inline std::vector<NameToken> tokenize(const std::string& name)
{
  std::vector<NameToken> tokens;
  std::size_t pos = 0;
  while (pos < name.size())
  {
    if (name[pos] >= '0' && name[pos] <= '9')
    {
      NameToken token;
      token.is_number = true;
      while (pos < name.size() && name[pos] == '0')
      {
        ++token.leading_zeros;
        ++pos;
      }
      while (pos < name.size() && name[pos] >= '0' && name[pos] <= '9')
        token.digits += name[pos++];
      tokens.push_back(token);
    }
    else
    {
      tokens.push_back(characterToken(nextCodePoint(name, pos)));
    }
  }
  return tokens;
}

/**
 * @brief Compares two tokens ignoring case, accents and leading zeros
 * @return negative if @p a goes first, positive if @p b goes first, 0 if they are equivalent
 */
inline int comparePrimary(const NameToken& a, const NameToken& b)
{
  if (a.is_number && b.is_number)
  {
    if (a.digits.size() != b.digits.size())
      return a.digits.size() < b.digits.size() ? -1 : 1;
    return a.digits.compare(b.digits);
  }

  // A number takes the place of the character '0' against other characters
  uint32_t a_key = a.is_number ? static_cast<uint32_t>('0') : a.base;
  uint32_t b_key = b.is_number ? static_cast<uint32_t>('0') : b.base;
  if (a_key != b_key)
    return a_key < b_key ? -1 : 1;
  return 0;
}

/**
 * @brief Strict weak ordering of two names
 * @details Ties are broken level by level: letters and numeric values, then fewer leading zeros,
 *          then uppercase before lowercase, then unaccented before accented
 * @return negative if @p a goes first, positive if @p b goes first, 0 if the names are identical
 */
inline int compareNames(const std::string& a, const std::string& b)
{
  auto a_tokens = tokenize(a);
  auto b_tokens = tokenize(b);

  std::size_t common = std::min(a_tokens.size(), b_tokens.size());
  for (std::size_t i = 0; i < common; ++i)
  {
    int result = comparePrimary(a_tokens[i], b_tokens[i]);
    if (result != 0)
      return result;
  }
  if (a_tokens.size() != b_tokens.size())
    return a_tokens.size() < b_tokens.size() ? -1 : 1;

  for (std::size_t i = 0; i < common; ++i)
  {
    if (a_tokens[i].leading_zeros != b_tokens[i].leading_zeros)
      return a_tokens[i].leading_zeros < b_tokens[i].leading_zeros ? -1 : 1;
  }
  for (std::size_t i = 0; i < common; ++i)
  {
    if (a_tokens[i].is_upper != b_tokens[i].is_upper)
      return a_tokens[i].is_upper ? -1 : 1;
  }
  for (std::size_t i = 0; i < common; ++i)
  {
    if (a_tokens[i].is_accented != b_tokens[i].is_accented)
      return a_tokens[i].is_accented ? 1 : -1;
  }

  // Equivalent but different byte sequences, such as two different unfolded characters
  return a.compare(b);
}
}  // namespace detail

/**
 * @brief Display order of two programs
 * @details By name (see detail::compareNames), then the most recently saved first, then by id.
 *          saved_at is compared as text, which orders ISO 8601 timestamps chronologically
 * @return true if @p a is displayed before @p b
 */
inline bool comesBefore(const ProgramEntry& a, const ProgramEntry& b)
{
  int by_name = detail::compareNames(a.name, b.name);
  if (by_name != 0)
    return by_name < 0;
  if (a.saved_at != b.saved_at)
    return a.saved_at > b.saved_at;
  return a.id < b.id;
}

/**
 * @brief Sorts the programs in display order
 */
inline ProgramList sortProgramsByName(std::vector<ProgramEntry> programs)
{
  std::sort(programs.begin(), programs.end(), comesBefore);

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
